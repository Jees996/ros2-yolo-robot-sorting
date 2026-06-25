#!/usr/bin/env python3
"""Mech-Eye 相机控制库。

功能：
1. 按 IP 连接相机并输出日志。
2. 从配置文件加载并应用基础参数。
"""

from __future__ import annotations

import json
import logging
import re
from datetime import datetime
from pathlib import Path
from time import perf_counter
from typing import Any

import cv2
from mecheye.shared import show_error
from mecheye.area_scan_3d_camera import (
    Camera,
    CameraIntrinsics,
    Frame2D,
    Frame2DAnd3D,
    Scanning2DExposureMode,
    Scanning2DExposureTime,
    Scanning2DGain,
    Scanning3DExposureSequence,
)


DEFAULT_LOG_FORMAT = "%(asctime)s | %(levelname).1s | %(message)s"


def _build_logger(name: str = "MechEyeController", level: str = "INFO") -> logging.Logger:
    logger = logging.getLogger(name)
    if not logger.handlers:
        handler = logging.StreamHandler()
        handler.setFormatter(logging.Formatter(DEFAULT_LOG_FORMAT))
        logger.addHandler(handler)
    logger.setLevel(getattr(logging, level.upper(), logging.INFO))
    logger.propagate = False
    return logger


def load_config(config_path: str | Path) -> dict[str, Any]:
    """从磁盘读取 JSON 配置。"""
    path = Path(config_path)
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


class MechEyeController:
    """基于 Mech-Eye SDK 的可复用控制类。"""

    def __init__(self, log_level: str = "INFO") -> None:
        self.camera = Camera()
        self.connected_ip: str | None = None
        self.connected_model: str | None = None
        self.logger = _build_logger(level=log_level)

    @staticmethod
    def _status_ok(status: Any) -> bool:
        is_ok_fn = getattr(status, "is_ok", None)
        if callable(is_ok_fn):
            return bool(is_ok_fn())
        return False

    def connect_by_ip(self, ip: str) -> bool:
        """发现设备并连接到目标 IP 对应的相机。"""
        self.logger.info("连接开始 ip=%s", ip)

        camera_infos = Camera.discover_cameras()
        if not camera_infos:
            self.logger.error("连接失败 ip=%s 原因=未发现相机", ip)
            return False

        target = None
        for info in camera_infos:
            if info.ip_address == ip:
                target = info
                break

        if target is None:
            discovered = [info.ip_address for info in camera_infos]
            self.logger.error(
                "连接失败 ip=%s 原因=未找到目标IP 可用IP=%s",
                ip,
                discovered,
            )
            return False

        status = self.camera.connect(target)
        if not self._status_ok(status):
            show_error(status)
            self.logger.error("连接失败 ip=%s 原因=SDK连接失败", ip)
            return False

        self.connected_ip = target.ip_address
        self.connected_model = target.model
        self.logger.info(
            "连接成功 ip=%s 型号=%s",
            self.connected_ip,
            self.connected_model,
        )
        return True

    def apply_basic_settings(self, config: dict[str, Any]) -> None:
        """连接后按配置应用基础参数。"""
        capture_cfg = config.get("capture", {})
        user_set = self.camera.current_user_set()

        # ========== 2D 曝光模式设置 ==========
        # 支持的模式及说明：
        # - Timed: 手动控制曝光时间，适合需要精细控制亮度的场景
        # - Auto: 自动调节曝光时间，相机自动适应光线变化
        # - HDR: 高动态范围模式，使用多个曝光获取更大的动态范围
        # - Flash: 根据闪光灯脉冲同步曝光，适合使用外部闪光灯的场景
        # 
        # 注意：设置 exposure_2d_ms 只在 Timed 模式下有效；其他模式下该设置会被忽略。
        exposure_2d_mode = capture_cfg.get("exposure_2d_mode", "Auto")
        if exposure_2d_mode:
            # 将模式字符串映射到SDK枚举值
            mode_map = {
                "Timed": getattr(Scanning2DExposureMode, "Value_Timed"),
                "Auto": getattr(Scanning2DExposureMode, "Value_Auto"),
                "HDR": getattr(Scanning2DExposureMode, "Value_HDR"),
                "Flash": getattr(Scanning2DExposureMode, "Value_Flash"),
            }
            mode_value = mode_map.get(exposure_2d_mode)
            if mode_value is not None:
                status = user_set.set_enum_value(Scanning2DExposureMode.name, mode_value)
                show_error(status)
                if self._status_ok(status):
                    self.logger.info(
                        "参数已设置 2D曝光模式=%s (说明: Timed=手动模式 Auto=自动模式 HDR=高动态范围 Flash=闪光灯模式)",
                        exposure_2d_mode,
                    )
                else:
                    self.logger.warning("参数设置失败 2D曝光模式=%s", exposure_2d_mode)
            else:
                self.logger.warning(
                    "参数设置失败 2D曝光模式=%s (可选值: Timed, Auto, HDR, Flash)",
                    exposure_2d_mode,
                )

        # 仅在 Timed 模式下设置曝光时间
        exposure_2d_ms = capture_cfg.get("exposure_2d_ms")
        if exposure_2d_ms is not None:
            status = user_set.set_float_value(Scanning2DExposureTime.name, float(exposure_2d_ms))
            show_error(status)
            if self._status_ok(status):
                self.logger.info(
                    "参数已设置 2D曝光时间(ms)=%s (仅在Timed模式下生效)",
                    exposure_2d_ms,
                )
            else:
                self.logger.warning(
                    "参数设置失败 2D曝光时间(ms)=%s (检查曝光模式是否为Timed)",
                    exposure_2d_ms,
                )

        # ========== 2D 增益（曝光度）设置 ==========
        # 增益参数说明：
        # - 范围通常在 0.0~2.0 之间（具体范围取决于相机型号）
        # - 值 < 1.0: 降低增益，图像变暗（降噪，减少过曝）
        # - 值 = 1.0: 标准增益（默认值）
        # - 值 > 1.0: 增加增益，图像变亮（增加曝光度，可能引入更多噪声）
        # 与曝光时间结合使用能获得更精细的亮度控制。
        gain_2d = capture_cfg.get("gain_2d")
        if gain_2d is not None:
            status = user_set.set_float_value(Scanning2DGain.name, float(gain_2d))
            show_error(status)
            if self._status_ok(status):
                mode_note = "在Timed(手动)模式下效果不明显，通过调整曝光时间来控制亮度" if exposure_2d_mode == "Timed" else ""
                self.logger.info(
                    "参数已设置 2D增益=%s (范围: 0.0-2.0, 1.0为标准增益) %s",
                    gain_2d,
                    mode_note,
                )
            else:
                self.logger.warning(
                    "参数设置失败 2D增益=%s (检查值是否在有效范围内)",
                    gain_2d,
                )

        # ========== 3D 曝光序列设置 ==========
        exposure_3d_seq = capture_cfg.get("exposure_3d_sequence_ms")
        if exposure_3d_seq:
            values = [float(v) for v in exposure_3d_seq]
            status = user_set.set_float_array_value(Scanning3DExposureSequence.name, values)
            show_error(status)
            if self._status_ok(status):
                self.logger.info("参数已设置 3D曝光序列(ms)=%s", values)
            else:
                self.logger.warning("参数设置失败 3D曝光序列(ms)=%s", values)

    def connect_from_config(self, config: dict[str, Any]) -> bool:
        """使用配置连接并应用基础参数。"""
        camera_cfg = config.get("camera", {})
        ip = camera_cfg.get("ip", "")

        if not ip:
            self.logger.error("连接失败 原因=配置缺少IP")
            return False

        ok = self.connect_by_ip(ip)
        if not ok:
            return False

        try:
            self.apply_basic_settings(config)
        except Exception as exc:  # 参数应用失败时保持连接，便于后续处理。
            self.logger.warning("应用参数异常 error=%s", exc)

        expected_model = camera_cfg.get("model")
        if expected_model and self.connected_model and expected_model != self.connected_model:
            self.logger.warning(
                "型号与配置不一致 期望=%s 实际=%s",
                expected_model,
                self.connected_model,
            )

        return True

    @staticmethod
    def _extract_numeric(data: dict[str, Any], keys: list[str]) -> float | None:
        for key in keys:
            if key in data:
                value = data[key]
                if isinstance(value, bool):
                    continue
                if isinstance(value, (int, float)):
                    return float(value)
                if isinstance(value, str):
                    try:
                        return float(value)
                    except ValueError:
                        continue
        return None

    @staticmethod
    def _to_jsonable(value: Any, depth: int = 0) -> Any:
        if depth > 3:
            return repr(value)

        if value is None or isinstance(value, (str, int, float, bool)):
            return value

        if isinstance(value, dict):
            return {str(k): MechEyeController._to_jsonable(v, depth + 1) for k, v in value.items()}

        if isinstance(value, (list, tuple)):
            return [MechEyeController._to_jsonable(v, depth + 1) for v in value]

        fields: dict[str, Any] = {}
        for name in dir(value):
            if name.startswith("_"):
                continue
            try:
                attr = getattr(value, name)
            except Exception:
                continue
            if callable(attr):
                continue
            if isinstance(attr, (str, int, float, bool, list, tuple, dict)) or attr is None:
                fields[name] = MechEyeController._to_jsonable(attr, depth + 1)

        if fields:
            return fields
        return repr(value)

    @staticmethod
    def _normalize_intrinsics(raw: Any) -> dict[str, Any] | None:
        payload = MechEyeController._to_jsonable(raw)

        data: dict[str, Any]
        if isinstance(payload, dict):
            data = payload
        else:
            data = {"value": payload}

        camera_matrix = data.get("camera_matrix")
        fx = fy = cx = cy = None

        if isinstance(camera_matrix, list):
            flat = []
            for item in camera_matrix:
                if isinstance(item, list):
                    flat.extend(item)
                else:
                    flat.append(item)
            if len(flat) >= 9:
                try:
                    fx = float(flat[0])
                    fy = float(flat[4])
                    cx = float(flat[2])
                    cy = float(flat[5])
                except (TypeError, ValueError):
                    fx = fy = cx = cy = None

        if fx is None:
            fx = MechEyeController._extract_numeric(
                data,
                ["fx", "f_x", "focal_x", "focal_length_x", "camera_fx", "focalLengthX"],
            )
        if fy is None:
            fy = MechEyeController._extract_numeric(
                data,
                ["fy", "f_y", "focal_y", "focal_length_y", "camera_fy", "focalLengthY"],
            )
        if cx is None:
            cx = MechEyeController._extract_numeric(
                data,
                ["cx", "c_x", "principal_x", "principal_point_x", "camera_cx", "principalPointX"],
            )
        if cy is None:
            cy = MechEyeController._extract_numeric(
                data,
                ["cy", "c_y", "principal_y", "principal_point_y", "camera_cy", "principalPointY"],
            )

        width = MechEyeController._extract_numeric(data, ["width", "image_width", "resolution_x", "cols"])
        height = MechEyeController._extract_numeric(data, ["height", "image_height", "resolution_y", "rows"])

        distortion: list[float] = []
        dist_any = data.get("distortion")
        if isinstance(dist_any, list):
            for v in dist_any:
                if isinstance(v, (int, float)):
                    distortion.append(float(v))

        dist_coeffs = data.get("distortion_coefficients") or data.get("dist_coeffs")
        if isinstance(dist_coeffs, list) and not distortion:
            for v in dist_coeffs:
                if isinstance(v, (int, float)):
                    distortion.append(float(v))

        radial_tangent = []
        for k in ["k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6"]:
            val = MechEyeController._extract_numeric(data, [k, k.upper()])
            if val is not None:
                radial_tangent.append(val)
        if radial_tangent and not distortion:
            distortion = radial_tangent

        if fx is None or fy is None or cx is None or cy is None:
            return None

        result: dict[str, Any] = {
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
            "camera_matrix": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
        }
        if width is not None and height is not None:
            result["image_size"] = {"width": int(width), "height": int(height)}
        if distortion:
            result["distortion"] = distortion
        return {"normalized": result, "raw": data}

    def _collect_intrinsics_api_candidates(self) -> dict[str, list[str]]:
        pattern = re.compile(r"intri|calib|param|matrix|dist", re.IGNORECASE)
        camera_methods = [m for m in dir(self.camera) if not m.startswith("_") and pattern.search(m)]

        frame_methods: list[str] = []
        try:
            frame_3d = Frame2DAnd3D().frame_3d()
            frame_methods = [m for m in dir(frame_3d) if not m.startswith("_") and pattern.search(m)]
        except Exception as exc:
            frame_methods = [f"<frame3d_unavailable: {exc}>"]

        return {"camera": sorted(camera_methods), "frame3d": sorted(frame_methods)}

    @staticmethod
    def _extract_intrinsics_section(section: Any) -> dict[str, Any] | None:
        try:
            camera_matrix = getattr(section, "camera_matrix")
            camera_distortion = getattr(section, "camera_distortion")

            fx = float(getattr(camera_matrix, "fx"))
            fy = float(getattr(camera_matrix, "fy"))
            cx = float(getattr(camera_matrix, "cx"))
            cy = float(getattr(camera_matrix, "cy"))

            k1 = float(getattr(camera_distortion, "k1"))
            k2 = float(getattr(camera_distortion, "k2"))
            p1 = float(getattr(camera_distortion, "p1"))
            p2 = float(getattr(camera_distortion, "p2"))
            k3 = float(getattr(camera_distortion, "k3"))
        except Exception:
            return None

        return {
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
            "camera_matrix": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
            "distortion": [k1, k2, p1, p2, k3],
        }

    def _read_intrinsics_wrapped(self) -> dict[str, Any]:
        wrapped = CameraIntrinsics()
        status = self.camera.get_camera_intrinsics(wrapped)
        if not self._status_ok(status):
            raise RuntimeError(f"get_camera_intrinsics failed: {status}")

        texture = self._extract_intrinsics_section(getattr(wrapped, "texture"))
        depth = self._extract_intrinsics_section(getattr(wrapped, "depth"))

        if texture is None and depth is None:
            raise RuntimeError("wrapped CameraIntrinsics parsed no section")

        primary = texture if texture is not None else depth
        assert primary is not None

        result = dict(primary)
        result["sections"] = {
            "texture": texture,
            "depth": depth,
        }
        result["raw"] = self._to_jsonable(wrapped)
        return result

    def get_camera_intrinsics(self) -> dict[str, Any] | None:
        """读取相机内参并返回标准化结构。"""
        if self.connected_ip is None:
            self.logger.error("读取内参失败 原因=相机未连接")
            return None

        attempts: list[str] = []
        frame_cache: Frame2DAnd3D | None = None

        def ensure_frame() -> Frame2DAnd3D:
            nonlocal frame_cache
            if frame_cache is None:
                frame_cache = Frame2DAnd3D()
                status = self.camera.capture_2d_and_3d(frame_cache)
                if not self._status_ok(status):
                    raise RuntimeError(f"capture_2d_and_3d failed: {status}")
            return frame_cache

        candidates: list[tuple[str, Any]] = [
            (
                "camera.get_camera_intrinsics(CameraIntrinsics)",
                lambda: self._read_intrinsics_wrapped(),
            ),
            (
                "camera.current_user_set().get_camera_intrinsics()",
                lambda: self.camera.current_user_set().get_camera_intrinsics(),
            ),
            (
                "camera.current_user_set().get_camera_intrinsic_parameters()",
                lambda: self.camera.current_user_set().get_camera_intrinsic_parameters(),
            ),
            (
                "frame_3d.get_camera_intrinsics()",
                lambda: ensure_frame().frame_3d().get_camera_intrinsics(),
            ),
            (
                "frame_3d.get_intrinsics()",
                lambda: ensure_frame().frame_3d().get_intrinsics(),
            ),
            ("frame_3d.intrinsics()", lambda: ensure_frame().frame_3d().intrinsics()),
        ]

        for api_name, func in candidates:
            try:
                raw_intrinsics = func()
            except AttributeError as exc:
                attempts.append(f"{api_name}: not found ({exc})")
                continue
            except Exception as exc:
                attempts.append(f"{api_name}: failed ({exc})")
                continue

            if isinstance(raw_intrinsics, dict) and {"fx", "fy", "cx", "cy"}.issubset(raw_intrinsics.keys()):
                raw_intrinsics["source_api"] = api_name
                raw_intrinsics["timestamp"] = datetime.now().isoformat(timespec="seconds")
                self.logger.info(
                    "读取内参成功 source=%s fx=%.6f fy=%.6f",
                    api_name,
                    raw_intrinsics["fx"],
                    raw_intrinsics["fy"],
                )
                return raw_intrinsics

            normalized = self._normalize_intrinsics(raw_intrinsics)
            if normalized is None:
                attempts.append(f"{api_name}: returned but not parseable")
                continue

            result = normalized["normalized"]
            result["source_api"] = api_name
            result["timestamp"] = datetime.now().isoformat(timespec="seconds")
            result["raw"] = normalized["raw"]

            self.logger.info("读取内参成功 source=%s fx=%.6f fy=%.6f", api_name, result["fx"], result["fy"])
            return result

        candidates_report = self._collect_intrinsics_api_candidates()
        self.logger.error("读取内参失败 所有候选调用均不可用")
        for line in attempts:
            self.logger.error("调用记录 %s", line)
        self.logger.error("可疑API camera=%s frame3d=%s", candidates_report["camera"], candidates_report["frame3d"])
        return None

    def _resolve_output_dir(self, config: dict[str, Any]) -> Path:
        """解析并创建输出目录。"""
        paths_cfg = config.get("paths", {})
        output_dir = Path(paths_cfg.get("output_dir", "output"))
        if not output_dir.is_absolute():
            output_dir = Path.cwd() / output_dir
        output_dir.mkdir(parents=True, exist_ok=True)
        return output_dir

    def _save_bgr_image(self, bgr: Any, config: dict[str, Any], file_name: str | None = None) -> str | None:
        """保存BGR图像并返回路径。"""
        actual_w, actual_h = int(bgr.shape[1]), int(bgr.shape[0])
        output_dir = self._resolve_output_dir(config)

        if file_name is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            file_name = f"image_2d_{timestamp}.png"

        save_path = output_dir / file_name
        ok = cv2.imwrite(str(save_path), bgr)
        if not ok:
            self.logger.error("保存失败 路径=%s", save_path)
            return None

        self.logger.info("保存成功 路径=%s 分辨率=%sx%s", save_path, actual_w, actual_h)
        print(f"图片分辨率: {actual_w}x{actual_h}")
        return str(save_path)



    def capture_and_save_2d_image(self, config: dict[str, Any], file_name: str | None = None) -> str | None:
        if self.connected_ip is None:
            self.logger.error("采集失败 原因=相机未连接")
            return None

        frame_2d = Frame2D()
        status = self.camera.capture_2d(frame_2d)
        if not self._status_ok(status):
            show_error(status)
            self.logger.error("采集失败 原因=2D采集失败")
            return None

        rgb = frame_2d.get_color_image().data()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        return self._save_bgr_image(bgr, config, file_name)

    def capture_2d_and_depth_at_point(
        self,
        config: dict[str, Any],
        point: tuple[int, int] | dict[str, int] | None = None,
        file_name: str | None = None,
        save_image: bool = True,
    ) -> dict[str, Any] | None:
        """拍摄2D图像并读取指定像素点深度。

        point:
            - None: 使用中心点
            - (x, y): 像素坐标
            - {"x": int, "y": int}: 像素坐标
        """
        if self.connected_ip is None:
            self.logger.error("采集失败 原因=相机未连接")
            return None

        frame_all = Frame2DAnd3D()
        status = self.camera.capture_2d_and_3d(frame_all)
        if not self._status_ok(status):
            show_error(status)
            self.logger.error("采集失败 原因=2D+3D联合采集失败")
            return None

        color_map = frame_all.frame_2d().get_color_image()
        rgb = color_map.data()
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        image_h, image_w = int(color_map.height()), int(color_map.width())

        if point is None:
            cfg_point = config.get("capture", {}).get("depth_point")
            if isinstance(cfg_point, dict) and "x" in cfg_point and "y" in cfg_point:
                x = int(cfg_point["x"])
                y = int(cfg_point["y"])
            else:
                x = image_w // 2
                y = image_h // 2
        elif isinstance(point, dict):
            x = int(point.get("x", image_w // 2))
            y = int(point.get("y", image_h // 2))
        else:
            x, y = int(point[0]), int(point[1])

        if x < 0 or y < 0 or x >= image_w or y >= image_h:
            self.logger.error(
                "深度点越界 point=(%s,%s) 有效范围=x:[0,%s] y:[0,%s]",
                x,
                y,
                image_w - 1,
                image_h - 1,
            )
            return None

        depth_map = frame_all.frame_3d().get_depth_map()
        depth_w, depth_h = int(depth_map.width()), int(depth_map.height())
        if depth_w != image_w or depth_h != image_h:
            self.logger.warning(
                "2D与深度分辨率不一致 2D=%sx%s depth=%sx%s 将按最小范围取点",
                image_w,
                image_h,
                depth_w,
                depth_h,
            )
            x = min(x, depth_w - 1)
            y = min(y, depth_h - 1)

        depth_xyz = depth_map[y * depth_w + x]
        depth_mm = float(depth_xyz.z)

        saved_path: str | None = None
        if save_image:
            saved_path = self._save_bgr_image(bgr, config, file_name)
            if saved_path is None:
                return None

        self.logger.info("深度查询结果 point=(%s,%s) depth_mm=%.3f", x, y, depth_mm)
        return {
            "image_path": saved_path,
            "point": {"x": x, "y": y},
            "depth_mm": depth_mm,
        }

    def preview_2d_live(self, config: dict[str, Any], window_name: str = "Mech-Eye 2D Live") -> bool:
        """实时显示2D画面（含FPS），按 s 拍照，按 h 打印中心点深度，按 q 或 ESC 退出。"""
        if self.connected_ip is None:
            self.logger.error("预览失败 原因=相机未连接")
            return False

        frame_2d = Frame2D()
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        self.logger.info("实时预览开始 按s拍照，按h打印中心点深度，按q或ESC退出")
        prev_time = perf_counter()
        fps = 0.0

        try:
            while True:
                status = self.camera.capture_2d(frame_2d)
                if not self._status_ok(status):
                    show_error(status)
                    self.logger.error("预览中断 原因=2D采集失败")
                    return False

                rgb = frame_2d.get_color_image().data()
                bgr_raw = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                bgr_vis = bgr_raw.copy()

                now = perf_counter()
                dt = now - prev_time
                prev_time = now
                if dt > 0:
                    instant_fps = 1.0 / dt
                    fps = instant_fps if fps == 0.0 else (0.9 * fps + 0.1 * instant_fps)

                cv2.putText(
                    bgr_vis,
                    f"FPS: {fps:.1f}",
                    (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1.0,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    bgr_vis,
                    "s: save  h: center depth  q/ESC: quit",
                    (20, 75),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow(window_name, bgr_vis)

                key = cv2.waitKey(1) & 0xFF
                if key == ord("s"):
                    saved = self._save_bgr_image(bgr_raw, config)
                    if saved:
                        self.logger.info("预览拍照成功 路径=%s", saved)
                    else:
                        self.logger.error("预览拍照失败")
                elif key == ord("h"):
                    depth_result = self.capture_2d_and_depth_at_point(config, save_image=False)
                    if depth_result is None:
                        self.logger.error("中心点深度查询失败")
                    else:
                        point = depth_result["point"]
                        self.logger.info(
                            "中心点深度 point=(%s,%s) depth_mm=%.3f",
                            point["x"],
                            point["y"],
                            depth_result["depth_mm"],
                        )
                        print(
                            f"中心点深度: ({point['x']},{point['y']}) = {depth_result['depth_mm']:.3f} mm"
                        )
                elif key == ord("q") or key == 27:
                    self.logger.info("实时预览结束")
                    return True
        finally:
            cv2.destroyWindow(window_name)

    def disconnect(self) -> None:
        """安全断开连接。"""
        self.camera.disconnect()
        self.logger.info("已断开连接 ip=%s", self.connected_ip)
        self.connected_ip = None
        self.connected_model = None


if __name__ == "__main__":
    # 快速调用示例：python camera_controller.py ./camera_config.json
    import sys

    if len(sys.argv) < 2:
        print("用法: python camera_controller.py <config.json>")
        raise SystemExit(1)

    config = load_config(sys.argv[1])
    level = config.get("runtime", {}).get("log_level", "INFO")
    ctrl = MechEyeController(log_level=level)

    try:
        connected = ctrl.connect_from_config(config)
        print(f"connected={connected} ip={ctrl.connected_ip} model={ctrl.connected_model}")
    finally:
        if ctrl.connected_ip is not None:
            ctrl.disconnect()
