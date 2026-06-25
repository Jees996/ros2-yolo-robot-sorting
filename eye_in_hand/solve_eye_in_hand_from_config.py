#!/usr/bin/env python3
"""从转换后的 JSON 样本 config 求解 Eye-in-Hand 手眼标定（AX=XB）。

功能：
- 读取转换器输出的固定样本 config（默认 eye_in_hand/generated/handeye_samples.json）。
- 调用多个 OpenCV 手眼标定算法，按验证指标选择最优解。
- 将结果输出为固定名字的 config 文件到 eye_in_hand/output/（存在则覆盖）。

验证（建议且默认开启）：
- 标定板在 base 下的“位置一致性”（mm）：各帧 T_base_target 的平移离散程度。
- 标定板在 base 下的“旋转一致性”（deg）：各帧旋转离散程度。

注意：
- 相机 tvec 单位为 mm（来自 solvePnP），内部统一转为 m。
- 机器人 pose=[x,y,z,rx,ry,rz]：从 AUBO 示例可确认位置单位 m、姿态单位 rad。
  但 rx,
  ry,rz 的语义可能是 RPY 或 rotvec，这里会并行尝试并择优。
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable

import cv2
import numpy as np


METHODS: dict[str, int] = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def _atomic_write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, ensure_ascii=False, indent=2)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text + "\n", encoding="utf-8")
    tmp.replace(path)


def _inv_T(T: np.ndarray) -> np.ndarray:
    Rm = T[:3, :3]
    t = T[:3, 3:4]
    Ti = np.eye(4, dtype=float)
    Ti[:3, :3] = Rm.T
    Ti[:3, 3:4] = -Rm.T @ t
    return Ti


def _Rx(a: float) -> np.ndarray:
    ca, sa = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, ca, -sa], [0.0, sa, ca]], dtype=float)


def _Ry(b: float) -> np.ndarray:
    cb, sb = np.cos(b), np.sin(b)
    return np.array([[cb, 0.0, sb], [0.0, 1.0, 0.0], [-sb, 0.0, cb]], dtype=float)


def _Rz(c: float) -> np.ndarray:
    cc, sc = np.cos(c), np.sin(c)
    return np.array([[cc, -sc, 0.0], [sc, cc, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def _euler_xyz_intrinsic_to_R(angles: Iterable[float]) -> np.ndarray:
    a, b, c = [float(x) for x in angles]
    # 近似 SciPy: Rotation.from_euler('xyz', ...)（小写为 intrinsic）
    # intrinsic xyz 等价于 extrinsic zyx: R = Rz(c) @ Ry(b) @ Rx(a)
    return _Rz(c) @ _Ry(b) @ _Rx(a)


def _rotvec_to_R(rotvec: Iterable[float]) -> np.ndarray:
    r = np.asarray(list(rotvec), dtype=float).reshape(3, 1)
    Rm, _ = cv2.Rodrigues(r)
    return Rm


def _R_to_quat_xyzw(Rm: np.ndarray) -> np.ndarray:
    # 标准算法，返回 [x, y, z, w]
    m = Rm
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        S = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * S
        qx = (m[2, 1] - m[1, 2]) / S
        qy = (m[0, 2] - m[2, 0]) / S
        qz = (m[1, 0] - m[0, 1]) / S
    elif (m[0, 0] > m[1, 1]) and (m[0, 0] > m[2, 2]):
        S = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / S
        qx = 0.25 * S
        qy = (m[0, 1] + m[1, 0]) / S
        qz = (m[0, 2] + m[2, 0]) / S
    elif m[1, 1] > m[2, 2]:
        S = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / S
        qx = (m[0, 1] + m[1, 0]) / S
        qy = 0.25 * S
        qz = (m[1, 2] + m[2, 1]) / S
    else:
        S = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / S
        qx = (m[0, 2] + m[2, 0]) / S
        qy = (m[1, 2] + m[2, 1]) / S
        qz = 0.25 * S

    q = np.array([qx, qy, qz, qw], dtype=float)
    q = q / np.linalg.norm(q)
    return q


def _angle_between_R_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    R_rel = R1.T @ R2
    tr = float(np.trace(R_rel))
    c = (tr - 1.0) / 2.0
    c = float(np.clip(c, -1.0, 1.0))
    return float(np.degrees(np.arccos(c)))


def _R_to_euler_xyz_intrinsic_deg(Rm: np.ndarray) -> list[float]:
    # 对应 R = Rz(c) @ Ry(b) @ Rx(a)
    # 推导：
    # b = asin(-R[2,0])
    # a = atan2(R[2,1], R[2,2])
    # c = atan2(R[1,0], R[0,0])
    r20 = float(Rm[2, 0])
    b = np.arcsin(float(np.clip(-r20, -1.0, 1.0)))

    cb = np.cos(b)
    if abs(cb) < 1e-8:
        # 近似处理 gimbal lock：让 c=0
        a = np.arctan2(-float(Rm[0, 1]), float(Rm[1, 1]))
        c = 0.0
    else:
        a = np.arctan2(float(Rm[2, 1]), float(Rm[2, 2]))
        c = np.arctan2(float(Rm[1, 0]), float(Rm[0, 0]))

    return [float(np.degrees(a)), float(np.degrees(b)), float(np.degrees(c))]


def _pose6_to_T(pose6: Iterable[float], rot_repr: str) -> np.ndarray:
    vals = [float(v) for v in pose6]
    if len(vals) != 6:
        raise ValueError(f"pose6 长度应为 6，实际={len(vals)}")
    x, y, z, a, b, c = vals

    if rot_repr == "rpy_xyz":
        Rm = _euler_xyz_intrinsic_to_R([a, b, c])
    elif rot_repr == "rotvec":
        Rm = _rotvec_to_R([a, b, c])
    else:
        raise ValueError(rot_repr)

    T = np.eye(4, dtype=float)
    T[:3, :3] = Rm
    T[:3, 3] = [x, y, z]
    return T


def _rvec_tvec_to_T_target2cam(rvec: Iterable[float], tvec_mm: Iterable[float]) -> np.ndarray:
    r = np.asarray(list(rvec), dtype=float).reshape(3, 1)
    t_mm = np.asarray(list(tvec_mm), dtype=float).reshape(3, 1)
    t_m = t_mm * 1e-3
    R_tc, _ = cv2.Rodrigues(r)

    T = np.eye(4, dtype=float)
    T[:3, :3] = R_tc
    T[:3, 3:4] = t_m
    return T


def _rot_error_deg(R_list: list[np.ndarray]) -> tuple[float, float, float]:
    # 旋转均值：四元数平均（符号对齐）
    quats = np.stack([_R_to_quat_xyzw(Ri) for Ri in R_list], axis=0)
    for i in range(1, quats.shape[0]):
        if float(np.dot(quats[0], quats[i])) < 0.0:
            quats[i] *= -1.0
    q_mean = quats.mean(axis=0)
    q_mean = q_mean / np.linalg.norm(q_mean)

    # 将均值四元数转回矩阵
    qx, qy, qz, qw = [float(x) for x in q_mean.tolist()]
    R_mean = np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ],
        dtype=float,
    )

    angles = np.asarray([_angle_between_R_deg(R_mean, Ri) for Ri in R_list], dtype=float)
    return float(angles.mean()), float(angles.std()), float(angles.max())


@dataclass
class SolveSetting:
    pose_source: str  # tcp_pose | tool_pose
    rot_repr: str  # rpy_xyz | rotvec
    pose_direction: str  # base_T_gripper | gripper_T_base


@dataclass
class SolveResult:
    setting: SolveSetting
    method_name: str
    T_cam2gripper: np.ndarray
    pos_mean_mm: float
    pos_std_mm: float
    pos_max_mm: float
    rot_mean_deg: float
    rot_std_deg: float
    rot_max_deg: float
    used_indices: list[int]
    removed_indices: list[int]


def _compute_consistency(
    base_T_gripper_list: list[np.ndarray],
    T_cam2gripper: np.ndarray,
    T_target2cam_list: list[np.ndarray],
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    # T_base_target = T_base_gripper * T_gripper_cam * T_cam_target
    # 其中 T_gripper_cam = T_cam2gripper (cam->gripper) 的逆？
    # 注意我们的矩阵定义为 p_dst = T_dst_src * p_src。
    # - solvePnP 的 T_target2cam 实际是 T_cam_target (target->cam)
    # - calibrateHandEye 输出 T_cam2gripper 是 T_gripper_cam (cam->gripper)
    # 因此：T_base_target = T_base_gripper * T_gripper_cam * T_cam_target

    T_gripper_cam = T_cam2gripper

    translations = []
    rotations = []
    for T_base_gripper, T_cam_target in zip(base_T_gripper_list, T_target2cam_list):
        T_base_target = T_base_gripper @ T_gripper_cam @ T_cam_target
        translations.append(T_base_target[:3, 3])
        rotations.append(T_base_target[:3, :3])

    t_arr = np.stack(translations, axis=0)
    t_mean = t_arr.mean(axis=0)
    d = np.linalg.norm(t_arr - t_mean, axis=1) * 1000.0
    pos_mean, pos_std, pos_max = float(d.mean()), float(d.std()), float(d.max())

    rot_mean, rot_std, rot_max = _rot_error_deg(rotations)
    return (pos_mean, pos_std, pos_max), (rot_mean, rot_std, rot_max)


def _prepare_lists(
    records: list[dict[str, Any]],
    setting: SolveSetting,
    indices: list[int],
) -> tuple[
    list[np.ndarray],
    list[np.ndarray],
    list[np.ndarray],
    list[np.ndarray],
    list[np.ndarray],
    list[np.ndarray],
]:
    R_g2b: list[np.ndarray] = []
    t_g2b: list[np.ndarray] = []
    base_T_gripper_list: list[np.ndarray] = []
    T_target2cam_list: list[np.ndarray] = []

    for idx in indices:
        rec = records[idx]

        cam = rec.get("camera") or {}
        rob = rec.get("robot") or {}

        pose6 = rob.get(setting.pose_source)
        if pose6 is None:
            raise ValueError(f"record[{idx}] 缺少 robot.{setting.pose_source}")

        T_pose = _pose6_to_T(pose6, setting.rot_repr)

        # OpenCV calibrateHandEye 需要 gripper->base（R_gripper2base, t_gripper2base）
        # 本项目 AUBO 通常给的是“TCP 在 Base 下的位姿”，即 base_T_gripper（gripper->base）。
        if setting.pose_direction == "base_T_gripper":
            T_base_gripper = T_pose  # gripper -> base
            T_gripper2base = T_base_gripper
        elif setting.pose_direction == "gripper_T_base":
            T_gripper_base = T_pose  # base -> gripper
            T_base_gripper = _inv_T(T_gripper_base)  # gripper -> base
            T_gripper2base = T_base_gripper
        else:
            raise ValueError(setting.pose_direction)

        rvec = cam.get("rvec")
        tvec_mm = cam.get("tvec")
        if rvec is None or tvec_mm is None:
            raise ValueError(f"record[{idx}] 缺少 camera.rvec/tvec")

        T_cam_target = _rvec_tvec_to_T_target2cam(rvec, tvec_mm)

        base_T_gripper_list.append(T_base_gripper)
        T_target2cam_list.append(T_cam_target)

        R_g2b.append(T_gripper2base[:3, :3])
        t_g2b.append(T_gripper2base[:3, 3:4])

    R_t2c = [T[:3, :3] for T in T_target2cam_list]
    t_t2c = [T[:3, 3:4] for T in T_target2cam_list]

    return R_g2b, t_g2b, base_T_gripper_list, T_target2cam_list, R_t2c, t_t2c


def _solve_once(records: list[dict[str, Any]], setting: SolveSetting, method_name: str, method: int, indices: list[int]) -> SolveResult:
    (
        R_g2b,
        t_g2b,
        base_T_gripper_list,
        T_target2cam_list,
        R_t2c,
        t_t2c,
    ) = _prepare_lists(records, setting, indices)

    R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=method)

    T_cam2gripper = np.eye(4, dtype=float)
    T_cam2gripper[:3, :3] = R_cam2gripper
    T_cam2gripper[:3, 3] = np.asarray(t_cam2gripper, dtype=float).reshape(-1)

    (pos_mean, pos_std, pos_max), (rot_mean, rot_std, rot_max) = _compute_consistency(base_T_gripper_list, T_cam2gripper, T_target2cam_list)

    return SolveResult(
        setting=setting,
        method_name=method_name,
        T_cam2gripper=T_cam2gripper,
        pos_mean_mm=pos_mean,
        pos_std_mm=pos_std,
        pos_max_mm=pos_max,
        rot_mean_deg=rot_mean,
        rot_std_deg=rot_std,
        rot_max_deg=rot_max,
        used_indices=[int(i) for i in indices],
        removed_indices=[],
    )


def _prune_indices(
    records: list[dict[str, Any]],
    best: SolveResult,
    prune_ratio: float,
    prune_min_total: int,
    prune_min_keep: int,
) -> tuple[list[int], list[int]]:
    n = len(best.used_indices)
    if n < prune_min_total:
        return best.used_indices, []

    k = int(np.ceil(n * prune_ratio))
    k = max(1, k)
    k = min(k, max(0, n - prune_min_keep))
    if k <= 0:
        return best.used_indices, []

    # 计算每帧 board 原点在 base 下的位置误差（mm），按大到小剔除
    (
        _R_g2b,
        _t_g2b,
        base_T_gripper_list,
        T_target2cam_list,
        _R_t2c,
        _t_t2c,
    ) = _prepare_lists(records, best.setting, best.used_indices)

    T_gripper_cam = best.T_cam2gripper

    pts = []
    for T_base_gripper, T_cam_target in zip(base_T_gripper_list, T_target2cam_list):
        T_base_target = T_base_gripper @ T_gripper_cam @ T_cam_target
        pts.append(T_base_target[:3, 3])

    pts = np.asarray(pts, dtype=float)
    mean = pts.mean(axis=0)
    err = np.linalg.norm(pts - mean, axis=1) * 1000.0

    order = np.argsort(-err)  # desc
    remove_local = order[:k].tolist()

    removed_indices = [best.used_indices[i] for i in remove_local]
    kept_indices = [idx for j, idx in enumerate(best.used_indices) if j not in set(remove_local)]

    return kept_indices, removed_indices


def _load_samples_config(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _filter_records(raw_records: list[dict[str, Any]], rmse_threshold: float) -> tuple[list[dict[str, Any]], list[int]]:
    kept: list[dict[str, Any]] = []
    kept_src_idx: list[int] = []

    for src_idx, rec in enumerate(raw_records):
        cam = rec.get("camera") or {}
        rob = rec.get("robot")
        if rob is None:
            continue
        if cam.get("solve_ok") is not True:
            continue
        if cam.get("rvec") is None or cam.get("tvec") is None:
            continue
        rmse = cam.get("reproj_rmse_px")
        if rmse is None:
            continue
        try:
            rmse_f = float(rmse)
        except Exception:
            continue
        if rmse_f > rmse_threshold:
            continue

        kept.append(rec)
        kept_src_idx.append(src_idx)

    return kept, kept_src_idx


def _matrix_to_pose_dict(T: np.ndarray) -> dict[str, Any]:
    Rm = T[:3, :3]
    t = T[:3, 3]
    quat_xyzw = _R_to_quat_xyzw(Rm).tolist()
    euler_xyz_deg = _R_to_euler_xyz_intrinsic_deg(Rm)

    return {
        "matrix_4x4": T.tolist(),
        "translation_m": [float(x) for x in t.tolist()],
        "quaternion_xyzw": [float(x) for x in quat_xyzw],
        "euler_xyz_deg": [float(x) for x in euler_xyz_deg],
    }


def main() -> int:
    script_dir = Path(__file__).resolve().parent

    parser = argparse.ArgumentParser(description="Solve eye-in-hand calibration from converted samples config")
    parser.add_argument(
        "--config",
        default=str(script_dir / "generated" / "handeye_samples.json"),
        help="转换器输出的样本 JSON 路径（默认: eye_in_hand/generated/handeye_samples.json）",
    )
    parser.add_argument(
        "--output",
        default=str(script_dir / "output" / "handeye_result.json"),
        help="结果输出 JSON 路径（默认: eye_in_hand/output/handeye_result.json）",
    )
    parser.add_argument(
        "--rmse-threshold",
        type=float,
        default=0.2,
        help="过滤样本的重投影 RMSE 阈值(px)，默认 0.2",
    )
    parser.add_argument(
        "--pose-source",
        choices=["tcp_pose", "tool_pose", "both"],
        default="tcp_pose",
        help="机器人位姿来源：tcp_pose/tool_pose/both（默认 tcp_pose）",
    )
    parser.add_argument(
        "--parent-frame",
        default="base",
        help="结果里写入的 parent_frame（默认 base）",
    )
    parser.add_argument(
        "--child-frame",
        default="camera",
        help="结果里写入的 child_frame（默认 camera）",
    )
    parser.add_argument(
        "--no-prune",
        action="store_true",
        help="禁用离群帧剔除（默认启用，样本>=25 时才触发）",
    )
    parser.add_argument("--prune-ratio", type=float, default=0.20, help="剔除比例（默认 0.20）")
    parser.add_argument("--prune-min-total", type=int, default=25, help="触发剔除的最小样本数（默认 25）")
    parser.add_argument("--prune-min-keep", type=int, default=25, help="剔除后至少保留样本数（默认 25）")

    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.is_absolute():
        config_path = (Path.cwd() / config_path).resolve()

    data = _load_samples_config(config_path)
    raw_records = data.get("records") or []
    if not isinstance(raw_records, list) or not raw_records:
        raise RuntimeError("样本 config 中 records 为空")

    records, kept_src_idx = _filter_records(raw_records, rmse_threshold=float(args.rmse_threshold))
    if len(records) < 10:
        raise RuntimeError(f"有效样本不足（{len(records)} < 10），请检查采集数据或放宽 rmse 阈值")

    # 生成候选设置
    pose_sources = ["tcp_pose", "tool_pose"] if args.pose_source == "both" else [args.pose_source]

    settings: list[SolveSetting] = []
    for pose_source in pose_sources:
        for rot_repr in ("rpy_xyz", "rotvec"):
            for pose_direction in ("base_T_gripper", "gripper_T_base"):
                settings.append(SolveSetting(pose_source=pose_source, rot_repr=rot_repr, pose_direction=pose_direction))

    # 逐项求解与评估
    base_indices = list(range(len(records)))

    results: list[SolveResult] = []
    print("\n开始求解（将遍历多候选设置 + 多算法）")
    print(f"  样本数: raw={len(raw_records)} kept={len(records)} rmse_threshold={args.rmse_threshold}")

    for setting in settings:
        for method_name, method in METHODS.items():
            try:
                res = _solve_once(records, setting, method_name, method, base_indices)
            except Exception as exc:
                print(
                    "  跳过 setting={s} method={m} 原因={e}".format(
                        s=f"{setting.pose_source}/{setting.rot_repr}/{setting.pose_direction}",
                        m=method_name,
                        e=exc,
                    )
                )
                continue
            results.append(res)

    if not results:
        raise RuntimeError("没有任何可用的求解结果，请检查输入数据/约定")

    # 选优：位置一致性 mean(mm) 最小；再用旋转一致性 mean(deg) 做 tie-break
    results.sort(key=lambda r: (r.pos_mean_mm, r.rot_mean_deg))
    best = results[0]

    print("\n初次最优解：")
    print(
        "  best setting={s} method={m} pos_mean={pm:.3f}mm pos_max={px:.3f}mm rot_mean={rm:.3f}deg".format(
            s=f"{best.setting.pose_source}/{best.setting.rot_repr}/{best.setting.pose_direction}",
            m=best.method_name,
            pm=best.pos_mean_mm,
            px=best.pos_max_mm,
            rm=best.rot_mean_deg,
        )
    )

    removed: list[int] = []
    used = base_indices

    if not args.no_prune:
        used, removed = _prune_indices(
            records,
            best,
            prune_ratio=float(args.prune_ratio),
            prune_min_total=int(args.prune_min_total),
            prune_min_keep=int(args.prune_min_keep),
        )

        if removed:
            print(f"\n触发离群剔除：removed={len(removed)} kept={len(used)}")
            # 在同一 setting 下重新比较所有方法（更贴近你参考程序的策略）
            rerun: list[SolveResult] = []
            for method_name, method in METHODS.items():
                try:
                    rr = _solve_once(records, best.setting, method_name, method, used)
                    rr.removed_indices = [kept_src_idx[i] for i in removed]
                    rerun.append(rr)
                except Exception as exc:
                    print(f"  rerun 跳过 method={method_name} 原因={exc}")

            if rerun:
                rerun.sort(key=lambda r: (r.pos_mean_mm, r.rot_mean_deg))
                best = rerun[0]
                print("\n剔除后最优解更新为：")
                print(
                    "  best method={m} pos_mean={pm:.3f}mm pos_max={px:.3f}mm rot_mean={rm:.3f}deg".format(
                        m=best.method_name,
                        pm=best.pos_mean_mm,
                        px=best.pos_max_mm,
                        rm=best.rot_mean_deg,
                    )
                )
            else:
                # 仍然把被剔除的帧写入结果，便于排查
                best.removed_indices = [kept_src_idx[i] for i in removed]

    # 输出结果
    out_path = Path(args.output)
    if not out_path.is_absolute():
        out_path = (Path.cwd() / out_path).resolve()

    result_config: dict[str, Any] = {
        "meta": {
            "generated_at": datetime.now().isoformat(timespec="seconds"),
            "source_samples_config": str(config_path),
            "raw_record_count": len(raw_records),
            "kept_record_count": len(records),
            "rmse_threshold_px": float(args.rmse_threshold),
            "parent_frame": args.parent_frame,
            "child_frame": args.child_frame,
            "units": {
                "translation": "m",
                "robot_pose_position": "m",
                "robot_pose_angles": "rad",
                "camera_tvec": "mm (input) -> m (solve)",
            },
        },
        "best": {
            "method": best.method_name,
            "pose_source": best.setting.pose_source,
            "rot_repr": best.setting.rot_repr,
            "pose_direction": best.setting.pose_direction,
            "num_used": len(best.used_indices),
            "num_removed": len(best.removed_indices),
        },
        "T_cam2gripper": _matrix_to_pose_dict(best.T_cam2gripper),
        "validation": {
            "position_consistency_mm": {
                "mean": best.pos_mean_mm,
                "std": best.pos_std_mm,
                "max": best.pos_max_mm,
            },
            "rotation_consistency_deg": {
                "mean": best.rot_mean_deg,
                "std": best.rot_std_deg,
                "max": best.rot_max_deg,
            },
            "used_record_indices_in_kept_list": best.used_indices,
            "removed_record_indices_in_source_file": best.removed_indices,
        },
    }

    _atomic_write_json(out_path, result_config)

    print("\n结果已写入：")
    print(f"  {out_path}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
