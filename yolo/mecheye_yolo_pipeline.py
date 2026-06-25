from __future__ import annotations

import argparse
import importlib.util
import math
import os
import time
from pathlib import Path
from types import ModuleType
from typing import Any

import cv2
import numpy as np
from ultralytics import YOLO
from mecheye.area_scan_3d_camera import Frame2DAnd3D
from mecheye.shared import show_error


PACKAGE_DIR = Path(__file__).resolve().parent
# 默认使用仓库根目录下的外部相机配置（不再维护包内副本）。
# 支持从任意子目录启动时自动向上查找该相对路径。
DEFAULT_CONFIG_PATH = Path("camera") / "camera_config.json"
DEFAULT_MODEL_PATH = PACKAGE_DIR / "model" / "yolo11s-seg.pt"
# 当未显式指定 output_dir 且配置文件也未提供时，回退到当前目录下的 output。
DEFAULT_OUTPUT_DIR = Path("output")

DEFAULT_CONF_THRESHOLD = 0.7
DEFAULT_RETINA_MASKS = True
DEFAULT_CENTER_RADIUS = 7
DEFAULT_MASK_ALPHA = 0.35
DEFAULT_MASK_BIN_THRESHOLD = 0.5


def _find_upwards(start_dir: Path, relative_path: Path) -> Path | None:
    """从 start_dir 开始逐级向上查找 relative_path（例如 camera/camera_config.json）。"""
    start_dir = Path(start_dir).resolve()
    relative_path = Path(relative_path)
    for base in (start_dir, *start_dir.parents):
        candidate = base / relative_path
        if candidate.exists():
            return candidate
    return None


_EXTERNAL_CAMERA_CONTROLLER_MODULE: ModuleType | None = None


def _resolve_external_camera_controller_path() -> Path:
    """定位仓库根目录下的 camera/camera_controller.py。

    支持从任意子目录启动：优先从 cwd 向上查找；若失败再从本文件目录向上查找。
    """
    rel = Path("camera") / "camera_controller.py"
    found = _find_upwards(Path(os.getcwd()), rel)
    if found is not None:
        return found.resolve()

    found = _find_upwards(PACKAGE_DIR, rel)
    if found is not None:
        return found.resolve()

    raise FileNotFoundError(
        f"找不到外部相机库: {rel}. "
        "请确认仓库根目录存在 camera/camera_controller.py。"
    )


def _load_external_camera_controller_module() -> ModuleType:
    global _EXTERNAL_CAMERA_CONTROLLER_MODULE
    if _EXTERNAL_CAMERA_CONTROLLER_MODULE is not None:
        return _EXTERNAL_CAMERA_CONTROLLER_MODULE

    module_path = _resolve_external_camera_controller_path()
    spec = importlib.util.spec_from_file_location("_external_camera_controller", str(module_path))
    if spec is None or spec.loader is None:
        raise ImportError(f"无法加载外部相机库 spec: {module_path}")

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    _EXTERNAL_CAMERA_CONTROLLER_MODULE = module
    return module


_camera_controller = _load_external_camera_controller_module()
MechEyeController = getattr(_camera_controller, "MechEyeController")
load_config = getattr(_camera_controller, "load_config")


def _resolve_config_path(config_path: Path) -> Path:
    """解析配置文件路径。

    - 绝对路径：直接检查存在性
    - 相对路径：先按 cwd 解析；若不存在则从 cwd 向上逐级查找该相对路径
    """
    config_path = Path(config_path)
    if config_path.exists():
        return config_path.resolve()

    if not config_path.is_absolute():
        cwd = Path(os.getcwd())
        found = _find_upwards(cwd, config_path)
        if found is not None:
            return found.resolve()

    raise FileNotFoundError(
        f"找不到相机配置文件: {config_path}. "
        "请确认仓库根目录下存在 camera/camera_config.json，或通过参数覆盖：" \
        "--config /abs/path/to/camera_config.json 或 ROS 参数 config_path:=..."
    )


def _resolve_model_path(model_path: Path) -> Path:
    """解析模型文件路径。

    - 绝对路径：直接检查存在性
    - 相对路径：先按 cwd 解析；若不存在则从 cwd 向上逐级查找该相对路径
    """
    model_path = Path(model_path)
    if model_path.exists():
        return model_path.resolve()

    if not model_path.is_absolute():
        cwd = Path(os.getcwd())
        found = _find_upwards(cwd, model_path)
        if found is not None:
            return found.resolve()

    raise FileNotFoundError(
        f"找不到模型文件: {model_path}. "
        "请确认仓库根目录下存在 yolo/model/yolo11s-seg.pt，或通过参数覆盖：" \
        "--model /abs/path/to/model.pt 或 ROS 参数 model_path:=..."
    )


def _default_base_dir_for_config_relative_paths(config_path: Path) -> Path:
    """为配置文件中的相对路径（例如 paths.output_dir）提供一个稳定基准。

    - 若配置位于 <repo>/camera/camera_config.json，则以 <repo> 为基准
    - 否则以配置文件所在目录为基准
    """
    config_path = Path(config_path)
    if config_path.name == "camera_config.json" and config_path.parent.name == "camera":
        return config_path.parent.parent
    return config_path.parent


class YoloVisionRunner:
    def __init__(
        self,
        config_path: Path = DEFAULT_CONFIG_PATH,
        model_path: Path = DEFAULT_MODEL_PATH,
        output_dir: Path | None = None,
        conf_threshold: float | None = None,
        yolo_verbose: bool | None = None,
        runtime_verbose: bool | None = None,
    ) -> None:
        self.config_path = _resolve_config_path(Path(config_path))
        self.model_path = _resolve_model_path(Path(model_path))

        self.config = load_config(self.config_path)
        cfg_output = self.config.get("paths", {}).get("output_dir")

        resolved_output_dir: Path | None = None
        if output_dir is not None:
            # 显式覆盖：相对路径按 cwd 解析，行为与常见 CLI/ROS 参数一致。
            resolved_output_dir = Path(output_dir)
            if not resolved_output_dir.is_absolute():
                resolved_output_dir = Path(os.getcwd()) / resolved_output_dir
        elif isinstance(cfg_output, str) and cfg_output.strip():
            # 配置驱动：相对路径按“稳定基准”解析。
            resolved_output_dir = Path(cfg_output)
            if not resolved_output_dir.is_absolute():
                resolved_output_dir = _default_base_dir_for_config_relative_paths(self.config_path) / resolved_output_dir
        else:
            # 兜底：相对路径按 cwd 解析。
            resolved_output_dir = DEFAULT_OUTPUT_DIR
            if not resolved_output_dir.is_absolute():
                resolved_output_dir = Path(os.getcwd()) / resolved_output_dir

        self.output_dir = resolved_output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        yolo_cfg = self.config.get("yolo", {})

        self.conf_threshold = float(
            yolo_cfg.get(
                "conf_threshold",
                conf_threshold if conf_threshold is not None else DEFAULT_CONF_THRESHOLD,
            )
        )
        self.retina_masks = bool(yolo_cfg.get("retina_masks", DEFAULT_RETINA_MASKS))
        self.center_radius = int(yolo_cfg.get("center_radius", DEFAULT_CENTER_RADIUS))
        self.mask_alpha = float(yolo_cfg.get("mask_alpha", DEFAULT_MASK_ALPHA))
        self.mask_bin_threshold = float(yolo_cfg.get("mask_bin_threshold", DEFAULT_MASK_BIN_THRESHOLD))
        self.yolo_verbose = bool(
            yolo_verbose if yolo_verbose is not None else yolo_cfg.get("verbose", False)
        )
        runtime_cfg = self.config.get("runtime", {})
        self.runtime_verbose = bool(
            runtime_verbose if runtime_verbose is not None else runtime_cfg.get("verbose", False)
        )
        self._frame_seq = 0

        log_level = self.config.get("runtime", {}).get("log_level", "INFO")
        self.controller = MechEyeController(log_level=log_level)
        self.model = YOLO(str(self.model_path))
        self.model_names = getattr(self.model, "names", {})

        self._log(
            "[YOLO] 初始化完成: "
            f"model={self.model_path.name}, task={getattr(self.model, 'task', 'unknown')}, "
            f"class_count={len(self.model_names) if isinstance(self.model_names, dict) else 'unknown'}, "
            f"conf={self.conf_threshold}, verbose={self.yolo_verbose}"
        )

    def _log(self, message: str) -> None:
        if self.runtime_verbose:
            print(message)

    @staticmethod
    def _point_xyz_at(point_cloud: Any, x: int, y: int) -> tuple[float, float, float] | None:
        # SDK: XYZ 来自 UntexturedPointCloud(PointXYZ)，不是 DepthMap(PointZ)。
        width, height = int(point_cloud.width()), int(point_cloud.height())
        if width <= 0 or height <= 0:
            return None
        x = max(0, min(x, width - 1))
        y = max(0, min(y, height - 1))
        try:
            point = point_cloud.at(y, x)  # at(row, col) -> at(y, x)
        except Exception:
            return None
        if not (hasattr(point, "x") and hasattr(point, "y") and hasattr(point, "z")):
            return None
        xyz = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(v) for v in xyz):
            return None
        return xyz if xyz[2] > 0 else None

    def _connect(self) -> bool:
        # 连接相机并输出关键连接信息（IP、连接状态、型号）。
        camera_ip = self.config.get("camera", {}).get("ip", "")
        self._log(f"[相机] IP: {camera_ip}")
        ok = self.controller.connect_from_config(self.config)
        self._log(f"[相机] 是否连接成功: {ok}")
        if ok:
            self._log(f"[相机] 已连接IP: {self.controller.connected_ip}")
            self._log(f"[相机] 型号: {self.controller.connected_model}")
        return ok

    def _capture(self) -> tuple[np.ndarray | None, Any | None, Any | None]:
        # 一次性采集 2D 图和 3D 数据：DepthMap(PointZ) + PointCloud(PointXYZ)。
        frame = Frame2DAnd3D()
        status = self.controller.camera.capture_2d_and_3d(frame)
        if not self.controller._status_ok(status):
            show_error(status)
            self._log("[相机] 是否获得图像: 否")
            return None, None, None

        color = frame.frame_2d().get_color_image()
        bgr = cv2.cvtColor(color.data(), cv2.COLOR_RGB2BGR)
        frame_3d = frame.frame_3d()
        depth_map = frame_3d.get_depth_map()
        point_cloud = frame_3d.get_untextured_point_cloud()
        return bgr, depth_map, point_cloud

    def _detect(self, bgr: np.ndarray, depth_map: Any, point_cloud: Any) -> tuple[np.ndarray, list[dict[str, Any]]]:
        # 用分割掩码几何矩计算中心点，再回查该像素对应的三维坐标。
        result = self.model.predict(
            source=bgr,
            conf=self.conf_threshold,
            retina_masks=self.retina_masks,
            save=False,
            verbose=self.yolo_verbose,
        )[0]

        vis = bgr.copy()
        detections: list[dict[str, Any]] = []

        masks = result.masks
        has_mask = masks is not None and len(masks.data) > 0
        if not has_mask:
            self._frame_seq += 1
            self._log(f"[识别] frame={self._frame_seq} det=0")
            return vis, detections

        assert masks is not None
        for i, mask_tensor in enumerate(masks.data):
            mask = (mask_tensor.cpu().numpy() > self.mask_bin_threshold).astype(np.uint8)
            m = cv2.moments(mask)
            if m["m00"] == 0:
                continue

            cx = int(m["m10"] / m["m00"])
            cy = int(m["m01"] / m["m00"])
            xyz_mm = self._point_xyz_at(point_cloud, cx, cy)

            cls_name = "unknown"
            conf = float("nan")
            if result.boxes is not None and i < len(result.boxes):
                box = result.boxes[i]
                cls_id = int(box.cls.item())
                cls_name = result.names.get(cls_id, str(cls_id))
                conf = float(box.conf.item())

            cv2.circle(vis, (cx, cy), self.center_radius, (0, 255, 0), -1)
            cv2.putText(vis, f"({cx},{cy})", (cx + 8, cy - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            # 半透明叠加掩码，便于快速核对分割区域与中心点是否匹配。
            overlay = np.zeros_like(vis)
            overlay[mask > 0] = (255, 0, 0)
            vis = cv2.addWeighted(vis, 1.0, overlay, self.mask_alpha, 0)

            xyz_dict = None
            depth_mm = None
            if xyz_mm is not None:
                xyz_dict = {
                    "x": xyz_mm[0],
                    "y": xyz_mm[1],
                    "z": xyz_mm[2],
                }
                # 兼容旧字段：保留 depth_mm 作为 z 值。
                depth_mm = xyz_mm[2]

            detections.append(
                {
                    "index": i,
                    "class": cls_name,
                    "confidence": conf,
                    "center": (cx, cy),
                    "xyz_mm": xyz_dict,
                    "depth_mm": depth_mm,
                }
            )

        self._frame_seq += 1
        xyz_count = sum(1 for det in detections if isinstance(det.get("xyz_mm"), dict))
        self._log(f"[识别] frame={self._frame_seq} det={len(detections)} xyz={xyz_count}")
        return vis, detections

    def _run_once(self) -> int:
        bgr, depth_map, point_cloud = self._capture()
        if bgr is None or depth_map is None or point_cloud is None:
            return 3

        vis, detections = self._detect(bgr, depth_map, point_cloud)
        out_file = self.output_dir / "single_shot_result.png"
        cv2.imwrite(str(out_file), vis)
        self._log(f"[输出] 保存结果: {out_file}")
        self._log(f"[输出] 检测数量: {len(detections)}")
        return 0

    def _run_preview(self) -> int:
        # 实时模式：持续采图+识别，按 q/ESC 退出。
        cv2.namedWindow("YOLO Preview", cv2.WINDOW_NORMAL)
        frame_id = 0
        last_ts = time.perf_counter()
        fps_ema: float | None = None
        try:
            while True:
                frame_id += 1
                now_ts = time.perf_counter()
                dt = now_ts - last_ts
                last_ts = now_ts
                if dt > 0:
                    fps = 1.0 / dt
                    fps_ema = fps if fps_ema is None else (0.9 * fps_ema + 0.1 * fps)
                bgr, depth_map, point_cloud = self._capture()
                if bgr is None or depth_map is None or point_cloud is None:
                    return 3

                vis, detections = self._detect(bgr, depth_map, point_cloud)
                detected = len(detections) > 0
                cv2.putText(
                    vis,
                    f"fps={fps_ema:.1f} frame={frame_id} det={len(detections)} found={'Y' if detected else 'N'}",
                    (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.9,
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

                # 显示识别到的坐标与深度信息（最多显示前 3 个，避免遮挡）。
                y = 65
                for det in detections[:3]:
                    center = det.get("center")
                    xyz = det.get("xyz_mm")
                    depth_mm = det.get("depth_mm")
                    if isinstance(xyz, dict):
                        info = (
                            f"idx={det.get('index')} center={center} "
                            f"xyz=({xyz.get('x'):.1f},{xyz.get('y'):.1f},{xyz.get('z'):.1f})mm "
                            f"depth={depth_mm:.1f}mm"
                        )
                    else:
                        info = (
                            f"idx={det.get('index')} center={center} "
                            f"xyz=None depth={depth_mm}"
                        )
                    cv2.putText(
                        vis,
                        info,
                        (20, y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (0, 255, 0) if detected else (0, 0, 255),
                        2,
                        cv2.LINE_AA,
                    )
                    y += 24
                cv2.imshow("YOLO Preview", vis)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q") or key == 27:
                    self._log("[预览] 已退出")
                    return 0
        finally:
            cv2.destroyWindow("YOLO Preview")

    def connect(self) -> bool:
        """公开连接接口，供 ROS2 节点复用。"""
        return self._connect()

    def process_one_frame(self) -> tuple[np.ndarray | None, list[dict[str, Any]]]:
        """采集一帧并执行识别，失败时返回 (None, [])."""
        bgr, depth_map, point_cloud = self._capture()
        if bgr is None or depth_map is None or point_cloud is None:
            return None, []
        return self._detect(bgr, depth_map, point_cloud)

    def disconnect(self) -> None:
        """公开断开接口，供 ROS2 节点复用。"""
        self.controller.disconnect()

    def run_pipeline(self, preview: bool) -> int:
        """函数开关：True 开实时预览，False 仅单次识别。"""
        # 对外统一入口：先连相机，再按开关选择单次或实时流程。
        if not self._connect():
            return 2
        try:
            if preview:
                return self._run_preview()
            return self._run_once()
        finally:
            self.disconnect()


def main() -> int:
    # 命令行入口：允许覆盖配置/模型/输出路径。
    parser = argparse.ArgumentParser(description="Mech-Eye + YOLO center-depth pipeline")
    parser.add_argument("--preview", action="store_true", help="True: 实时预览，False: 单次识别")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG_PATH), help="配置文件路径")
    parser.add_argument("--model", default=str(DEFAULT_MODEL_PATH), help="模型文件路径")
    parser.add_argument(
        "--output",
        default="",
        help="输出目录（为空则优先使用配置文件 paths.output_dir；都没有则回退到 ./output）",
    )
    parser.add_argument("--conf", type=float, default=None, help="覆盖配置文件中的 YOLO 置信度阈值")
    parser.add_argument("--yolo-verbose", action="store_true", help="强制打开YOLO推理过程日志")
    parser.add_argument("--runtime-verbose", action="store_true", help="打开运行期日志（相机/识别/输出）")
    args = parser.parse_args()

    runner = YoloVisionRunner(
        config_path=Path(args.config),
        model_path=Path(args.model),
        output_dir=(Path(args.output) if str(args.output).strip() else None),
        conf_threshold=args.conf,
        yolo_verbose=(True if args.yolo_verbose else None),
        runtime_verbose=bool(args.runtime_verbose),
    )
    print(f"[模型] 路径: {runner.model_path}")
    print(f"[配置] 路径: {runner.config_path}")
    return runner.run_pipeline(preview=args.preview)


if __name__ == "__main__":
    raise SystemExit(main())
