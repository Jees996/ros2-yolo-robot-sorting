#!/usr/bin/env python3
"""Eye-in-hand 一体化数据采集程序。

功能（按键需聚焦 OpenCV 窗口）：
- 实时显示标定板位姿解算后的可视化画面（每帧解算）
- s：保存一条记录（相机解算数据 + 机械臂位姿数据，写入同一个 TXT 会话文件）
- d：删除上一条记录（从 TXT 中移除最后一段记录）
- p/P：保存当前解算可视化 PNG
- q/ESC：退出

输出目录：eye_in_hand/output/
- TXT：eye_in_hand_YYYYMMDD_HHMMSS.txt
- PNG：eye_in_hand_viz_YYYYMMDD_HHMMSS_XXXX.png
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _fmt_list(values: Any) -> str:
    if values is None:
        return "None"
    if isinstance(values, np.ndarray):
        values = values.flatten().tolist()
    if isinstance(values, (list, tuple)):
        return "[" + ", ".join(f"{float(v):.6f}" if isinstance(v, (int, float)) else str(v) for v in values) + "]"
    return str(values)


@dataclass
class EyeInHandRecord:
    sample_index: int
    timestamp: str
    camera: dict[str, Any]
    robot: dict[str, Any] | None


class EyeInHandSession:
    def __init__(self, output_dir: Path) -> None:
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.session_started_at: str | None = None
        self.session_file_path: Path | None = None
        self.records: list[EyeInHandRecord] = []
        self.png_index = 0

    def _ensure_session_file(self) -> Path:
        if self.session_file_path is not None:
            return self.session_file_path

        self.session_started_at = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_file_path = self.output_dir / f"eye_in_hand_{self.session_started_at}.txt"
        self._write_session_file()
        print(f"✓ 记录文件已创建: {self.session_file_path}")
        return self.session_file_path

    def add_record(self, camera_result: dict[str, Any], robot_snapshot: dict[str, Any] | None) -> int:
        self._ensure_session_file()
        sample_index = len(self.records) + 1
        ts = datetime.now().isoformat(timespec="milliseconds")

        camera_block: dict[str, Any] = {
            "image_size": f"{camera_result.get('image_width')} x {camera_result.get('image_height')}",
            "blob_count": camera_result.get("blob_count"),
            "grid_ok": camera_result.get("grid_ok"),
            "matched_pattern": camera_result.get("matched_pattern"),
            "detect_type": camera_result.get("detect_type"),
            "model_type": camera_result.get("model_type"),
            "solve_ok": camera_result.get("solve_ok"),
            "reproj_rmse_px": camera_result.get("reproj_rmse_px"),
            "error_msg": camera_result.get("error_msg"),
            "rvec": None,
            "tvec": None,
        }

        rvec = camera_result.get("rvec")
        tvec = camera_result.get("tvec")
        if rvec is not None:
            camera_block["rvec"] = np.asarray(rvec).flatten()
        if tvec is not None:
            camera_block["tvec"] = np.asarray(tvec).flatten()

        record = EyeInHandRecord(
            sample_index=sample_index,
            timestamp=ts,
            camera=camera_block,
            robot=robot_snapshot,
        )
        self.records.append(record)
        self._write_session_file()
        return sample_index

    def delete_last(self) -> bool:
        if not self.records:
            print("当前没有可删除的记录")
            return False

        deleted = self.records.pop()
        self._write_session_file()
        print(f"✓ 已删除第{deleted.sample_index}次记录")
        return True

    def save_png(self, vis_bgr: NDArray[np.uint8] | None) -> Path | None:
        if vis_bgr is None:
            print("当前没有可保存的可视化画面")
            return None

        if self.session_started_at is None:
            self.session_started_at = datetime.now().strftime("%Y%m%d_%H%M%S")

        self.png_index += 1
        png_path = self.output_dir / f"eye_in_hand_viz_{self.session_started_at}_{self.png_index:04d}.png"
        cv2.imwrite(str(png_path), vis_bgr)
        print(f"✓ PNG已保存: {png_path}")
        return png_path

    def _build_lines(self) -> list[str]:
        lines: list[str] = []
        lines.append("=" * 72)
        lines.append(f"session_started_at: {self.session_started_at}")
        lines.append(f"record_count: {len(self.records)}")
        lines.append("=" * 72)
        lines.append("")

        for rec in self.records:
            lines.append(f"[record {rec.sample_index}]")
            lines.append(f"sample_index: {rec.sample_index}")
            lines.append(f"timestamp: {rec.timestamp}")
            lines.append("camera:")
            cam = rec.camera
            lines.append(f"  image_size: {cam.get('image_size')}")
            lines.append(f"  blob_count: {cam.get('blob_count')}")
            lines.append(f"  grid_ok: {cam.get('grid_ok')}")
            lines.append(f"  matched_pattern: {cam.get('matched_pattern')}")
            lines.append(f"  detect_type: {cam.get('detect_type')}")
            lines.append(f"  model_type: {cam.get('model_type')}")
            lines.append(f"  solve_ok: {cam.get('solve_ok')}")
            lines.append(f"  reproj_rmse_px: {cam.get('reproj_rmse_px')}")
            if cam.get("rvec") is not None:
                lines.append(f"  rvec: {_fmt_list(cam.get('rvec'))}")
            if cam.get("tvec") is not None:
                lines.append(f"  tvec: {_fmt_list(cam.get('tvec'))}")
            if cam.get("error_msg"):
                lines.append(f"  error_msg: {cam.get('error_msg')}")

            lines.append("robot:")
            if rec.robot is None:
                lines.append("  (none)")
            else:
                rob = rec.robot
                lines.append(f"  timestamp: {rob.get('timestamp')}")
                lines.append(f"  robot_model: {rob.get('robot_model')}")
                lines.append(f"  robot_ip: {rob.get('robot_ip')}")
                lines.append(f"  robot_name: {rob.get('robot_name')}")
                lines.append(f"  tcp_pose: {_fmt_list(rob.get('tcp_pose'))}")
                lines.append(f"  tool_pose: {_fmt_list(rob.get('tool_pose'))}")
                lines.append(f"  target_tcp_pose: {_fmt_list(rob.get('target_tcp_pose'))}")
                lines.append(f"  joint_positions: {_fmt_list(rob.get('joint_positions'))}")

            lines.append(f"[end record {rec.sample_index}]")
            lines.append("")

        if not self.records:
            lines.append("(no records)")

        return lines

    def _write_session_file(self) -> None:
        if self.session_file_path is None:
            # 还没开始保存，也无需落盘
            return
        content = "\n".join(self._build_lines()).rstrip() + "\n"
        self.session_file_path.write_text(content, encoding="utf-8")


def _render_vis(bgr: NDArray[np.uint8], result: dict[str, Any]) -> NDArray[np.uint8]:
    vis = bgr.copy()

    keypoints = result.get("keypoints") or []
    if keypoints:
        out = vis.copy()
        drawn = cv2.drawKeypoints(
            vis,
            keypoints,
            out,
            color=(0, 255, 0),
            flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS,
        )
        vis = np.asarray(drawn, dtype=np.uint8)

    circles = result.get("circles")
    pattern_size = result.get("pattern_size")
    if result.get("grid_ok") and circles is not None and pattern_size is not None:
        cv2.drawChessboardCorners(vis, pattern_size, circles, True)

    blob_count = int(result.get("blob_count", 0))
    matched_pattern = result.get("matched_pattern")
    solve_ok = bool(result.get("solve_ok"))
    rmse = result.get("reproj_rmse_px")
    status = f"blob={blob_count} grid={matched_pattern} solve={'OK' if solve_ok else 'FAIL'}"
    if rmse is not None:
        status += f" rmse={rmse:.2f}px"

    cv2.putText(vis, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.putText(
        vis,
        "s: save  d: delete  p: png  q/ESC: quit",
        (10, 65),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 255, 255),
        2,
    )
    return vis


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    camera_dir = repo_root / "camera"
    aubo_control_dir = repo_root / "aubo" / "control"

    # 让脚本在任意工作目录下运行也能导入到 camera/ 与 aubo/control/ 的模块
    sys.path.insert(0, str(camera_dir))
    sys.path.insert(0, str(aubo_control_dir))

    parser = argparse.ArgumentParser(description="Eye-in-hand capture: camera board pose + AUBO pose")
    parser.add_argument(
        "--board-config",
        default=str(camera_dir / "board_detect_config.json"),
        help="Path to camera board detection config JSON",
    )
    parser.add_argument(
        "--aubo-config",
        default=str(aubo_control_dir / "aubo_config.json"),
        help="Path to AUBO robot config JSON",
    )
    parser.add_argument(
        "--output-dir",
        default=str(Path(__file__).resolve().parent / "output"),
        help="Output directory for TXT/PNG",
    )
    args = parser.parse_args()

    board_config_path = Path(args.board_config).expanduser().resolve()
    aubo_config_path = Path(args.aubo_config).expanduser().resolve()
    output_dir = Path(args.output_dir).expanduser().resolve()

    if not board_config_path.exists():
        print(f"❌ board_config 不存在: {board_config_path}")
        return 1
    if not aubo_config_path.exists():
        print(f"❌ aubo_config 不存在: {aubo_config_path}")
        return 1

    try:
        from detect_board_pose import BoardPoseDetector  # type: ignore[import-not-found]
    except Exception as exc:
        print(f"❌ 导入相机检测模块失败: {exc}")
        return 2

    try:
        from aubo_client import AuboPoseClient  # type: ignore[import-not-found]
    except Exception as exc:
        print(f"❌ 导入AUBO客户端失败: {exc}")
        return 2

    board_config = _load_json(board_config_path)
    camera_config_rel = str(board_config.get("camera_config", "camera_config.json"))
    camera_config_path = (board_config_path.parent / camera_config_rel).resolve()
    if not camera_config_path.exists():
        print(f"❌ camera_config 不存在: {camera_config_path}")
        return 1

    # 避免 BoardPoseDetector 内部使用 Path.cwd() 解析相对输出目录导致跑偏
    board_config.setdefault("paths", {})
    board_config["paths"]["output_dir"] = str(output_dir)

    session = EyeInHandSession(output_dir)

    detector = BoardPoseDetector(camera_config_path, board_config)
    aubo_client = AuboPoseClient(aubo_config_path)

    try:
        # 连接机械臂
        if not aubo_client.connect():
            return 2
        if not aubo_client.login():
            return 3

        # 连接相机
        if not detector.camera_controller.connect_from_config(detector.camera_config):
            print("❌ 相机连接失败")
            return 2

        print("✓ 相机与机械臂连接成功")
        print("聚焦 OpenCV 窗口后按键: s=保存  d=删除  p=保存PNG  q=退出")

        window_name = "Eye-in-Hand Capture"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

        from mecheye.area_scan_3d_camera import Frame2D

        frame_2d = Frame2D()
        last_result: dict[str, Any] | None = None
        last_vis: NDArray[np.uint8] | None = None

        while True:
            status = detector.camera_controller.camera.capture_2d(frame_2d)
            if not detector.camera_controller._status_ok(status):
                print("❌ 相机采集失败")
                return 5

            rgb = frame_2d.get_color_image().data()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

            result = detector._detect_pose(bgr)
            vis = _render_vis(bgr, result)
            last_result = result
            last_vis = vis

            cv2.imshow(window_name, vis)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("s"):
                robot_snapshot = aubo_client.get_pose_snapshot()
                if last_result is None:
                    print("当前无相机结果")
                    continue
                idx = session.add_record(last_result, robot_snapshot)
                print(f"✓ 已保存第{idx}次记录")
            elif key == ord("d"):
                session.delete_last()
            elif key == ord("p") or key == ord("P"):
                session.save_png(last_vis)
            elif key == ord("q") or key == 27:
                print("退出")
                break

    except KeyboardInterrupt:
        print("\n退出")
        return 0
    except Exception as exc:
        print(f"\n❌ 发生错误: {exc}")
        import traceback

        traceback.print_exc()
        return 4
    finally:
        try:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
            cv2.waitKey(1)
        except Exception:
            pass

        try:
            if detector.camera_controller.connected_ip is not None:
                detector.camera_controller.disconnect()
        except Exception:
            pass

        try:
            aubo_client.disconnect()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
