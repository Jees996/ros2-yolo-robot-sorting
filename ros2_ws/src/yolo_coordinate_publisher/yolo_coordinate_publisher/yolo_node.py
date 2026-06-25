from __future__ import annotations

import importlib.util
import os
import select
import sys
import time
from pathlib import Path
from types import ModuleType
from typing import Any

import cv2
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from vision_interfaces.msg import Detection3D, Detection3DArray


DEFAULT_CONFIG_PATH = Path("camera") / "camera_config.json"         #配置文件地址
DEFAULT_MODEL_PATH = Path("yolo") / "model" / "yolo11s-seg.pt"      #模型文件地址


def _find_upwards(start_dir: Path, relative_path: Path) -> Path | None:
    """从 start_dir 开始逐级向上查找 relative_path（例如 yolo/mecheye_yolo_pipeline.py）。"""
    start_dir = Path(start_dir).resolve()
    relative_path = Path(relative_path)
    for base in (start_dir, *start_dir.parents):
        candidate = base / relative_path
        if candidate.exists():
            return candidate
    return None


_EXTERNAL_PIPELINE_MODULE: ModuleType | None = None


def _resolve_external_pipeline_path() -> Path:
    """定位仓库根目录下的 yolo/mecheye_yolo_pipeline.py。

    支持从任意子目录启动：优先从 cwd 向上查找；若失败再从本文件目录向上查找。
    """
    rel = Path("yolo") / "mecheye_yolo_pipeline.py"
    found = _find_upwards(Path(os.getcwd()), rel)
    if found is not None:
        return found.resolve()

    found = _find_upwards(Path(__file__).resolve().parent, rel)
    if found is not None:
        return found.resolve()

    raise FileNotFoundError(
        f"找不到外部视觉 pipeline: {rel}. "
        "请确认仓库根目录存在 yolo/mecheye_yolo_pipeline.py。"
    )


def _load_external_pipeline_module() -> ModuleType:
    global _EXTERNAL_PIPELINE_MODULE
    if _EXTERNAL_PIPELINE_MODULE is not None:
        return _EXTERNAL_PIPELINE_MODULE

    module_path = _resolve_external_pipeline_path()
    spec = importlib.util.spec_from_file_location("_external_mecheye_yolo_pipeline", str(module_path))
    if spec is None or spec.loader is None:
        raise ImportError(f"无法加载外部视觉 pipeline spec: {module_path}")

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    _EXTERNAL_PIPELINE_MODULE = module
    return module


_pipeline = _load_external_pipeline_module()
YoloVisionRunner = getattr(_pipeline, "YoloVisionRunner")


def ask_preview_with_timeout(timeout_sec: int = 5) -> bool:
    """启动时给用户一次手动选择预览开关，超时默认关闭。"""
    prompt = f"是否开启实时预览? 输入 y/yes/1 开启，{timeout_sec}s 内无输入默认关闭: "
    print(prompt, end="", flush=True)

    try:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    except (OSError, ValueError):
        readable = []
    if not readable:
        print("\n[节点] 超时未输入，默认关闭预览")
        return False

    answer = sys.stdin.readline()
    if not answer:
        print("[节点] 未读取到输入，默认关闭预览")
        return False

    answer = answer.strip().lower()
    enabled = answer in {"y", "yes", "1", "true", "on"}
    print(f"[节点] 预览开关: {'开启' if enabled else '关闭'}")
    return enabled


def resolve_preview_mode(raw_mode: Any, timeout_sec: int = 5) -> bool:
    if isinstance(raw_mode, bool):
        return raw_mode

    mode = str(raw_mode if raw_mode is not None else "ask").strip()
    # 兼容命令行传参被包裹引号的场景，例如 "'off'"、'"on"'
    while len(mode) >= 2 and mode[0] == mode[-1] and mode[0] in {"'", '"'}:
        mode = mode[1:-1].strip()
    mode = mode.lower()

    if mode in {"ask", ""}:
        return ask_preview_with_timeout(timeout_sec=timeout_sec)
    if mode in {"on", "true", "1", "yes", "y"}:
        return True
    if mode in {"off", "false", "0", "no", "n"}:
        return False
    print(f"[节点] 不支持的预览模式: {raw_mode!r}，默认关闭预览")
    return False


def parse_bool_value(raw_value: Any, default: bool = False) -> bool:
    if raw_value is None:
        return default
    if isinstance(raw_value, bool):
        return raw_value

    value = str(raw_value).strip().lower()
    if value in {"true", "1", "on", "yes", "y"}:
        return True
    if value in {"false", "0", "off", "no", "n", ""}:
        return False
    return default


def extract_preview_mode_from_argv(argv: list[str]) -> str | None:
    needle = "preview_mode:="
    for arg in argv:
        if needle not in arg:
            continue
        _, _, value = arg.partition(needle)
        return value.strip()
    return None


class YoloVisionNode(Node):
    def __init__(self, preview: bool | None = None) -> None:
        # 1) 基础初始化：定义节点名称
        super().__init__("yolo_vision_node")

        # 2) 按“每行一个参数”声明，便于直观维护与调试
        cfg_raw = self.declare_parameter("config_path", str(DEFAULT_CONFIG_PATH)).value
        mdl_raw = self.declare_parameter("model_path", str(DEFAULT_MODEL_PATH)).value
        out_raw = self.declare_parameter("output_dir", "").value
        topic_raw = self.declare_parameter("topic_name", "/vision/detections").value
        timer_raw = self.declare_parameter("timer_period", 0.2).value
        conf_raw = self.declare_parameter("conf_threshold", 0.7).value
        verbose_raw = self.declare_parameter("yolo_verbose", False).value
        runtime_verbose_raw = self.declare_parameter("runtime_verbose", False).value
        p_mode_raw = self.declare_parameter(
            "preview_mode",
            "ask",
            ParameterDescriptor(dynamic_typing=True),
        ).value

        def _safe_float(value: Any, default: float) -> float:
            try:
                return float(value)
            except (TypeError, ValueError):
                return default

        # 3) 参数解析（全部来源于 ROS 参数）
        config_path = Path(str(cfg_raw)).expanduser()
        if not config_path.is_absolute() and not config_path.exists():
            found = _find_upwards(Path(os.getcwd()), config_path)
            if found is not None:
                config_path = found
        self.config_path = config_path.resolve()

        model_path = Path(str(mdl_raw)).expanduser()
        output_dir_raw = str(out_raw).strip()
        output_dir = Path(output_dir_raw) if output_dir_raw else None
        topic_name = str(topic_raw or "/vision/detections")
        timer_period = max(0.1, _safe_float(timer_raw, 0.2))   #限制最小周期为 0.1s，防止频率过高导致循环拥塞
        conf_threshold = _safe_float(conf_raw, 0.7)
        yolo_verbose = parse_bool_value(verbose_raw, default=False)
        runtime_verbose = parse_bool_value(runtime_verbose_raw, default=False)

        # 预览开关优先级：构造参数 > 命令行 preview_mode > ROS 参数 preview_mode
        if preview is None:
            mode_from_argv = extract_preview_mode_from_argv(sys.argv)
            preview = resolve_preview_mode(mode_from_argv or p_mode_raw, timeout_sec=5)

        # 4) 实例化执行器并检查硬件连接
        self.runner = YoloVisionRunner(
            config_path=self.config_path,
            model_path=model_path,
            output_dir=output_dir,
            conf_threshold=conf_threshold,
            yolo_verbose=yolo_verbose,
            runtime_verbose=runtime_verbose,
        )

        if not self.runner.connect():
            raise RuntimeError("相机连接失败，节点无法启动")

        # 5) UI 与通信资源分配
        self.preview = preview
        if self.preview:
            cv2.namedWindow("YOLO ROS2 Preview", cv2.WINDOW_NORMAL)
            self._last_frame_ts, self._fps_ema = time.perf_counter(), None

        self.publisher_ = self.create_publisher(Detection3DArray, topic_name, 10)
        # 限制最小周期为 0.1s，防止频率过高导致循环拥塞
        self.timer = self.create_timer(timer_period, self._on_timer)

        self.get_logger().info(
            f"YOLO节点就绪! config={self.config_path}, 话题: {topic_name}, 预览: {self.preview}, runtime_verbose={runtime_verbose}"
        )

    def _make_detection_msg(self, raw_det: dict[str, Any]) -> Detection3D | None:
        xyz_mm = raw_det.get("xyz_mm")
        if not isinstance(xyz_mm, dict):
            return None

        try:
            det = Detection3D()
            det.index = int(raw_det["index"])
            det.class_name = str(raw_det["class"])
            det.confidence = float(raw_det["confidence"])

            center = raw_det["center"]
            det.center_u = float(center[0])
            det.center_v = float(center[1])

            det.camera_point.x = float(xyz_mm["x"]) / 1000.0
            det.camera_point.y = float(xyz_mm["y"]) / 1000.0
            det.camera_point.z = float(xyz_mm["z"]) / 1000.0
            det.depth = float(raw_det["depth_mm"]) / 1000.0
            return det
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(f"检测结果字段类型异常，跳过目标: {exc}")
            return None

    def _on_timer(self) -> None:                    #定时器回调：采集、处理、发布
        vis, detections = self.runner.process_one_frame()
        if vis is None:
            self.get_logger().warning("采图失败，本次跳过")
            return

        fps_text = ""
        if self.preview:
            now_ts = time.perf_counter()
            dt = now_ts - getattr(self, "_last_frame_ts", now_ts)
            self._last_frame_ts = now_ts
            if dt > 0:
                fps = 1.0 / dt
                self._fps_ema = fps if self._fps_ema is None else (0.9 * self._fps_ema + 0.1 * fps)
                fps_text = f"fps={self._fps_ema:.1f} "

        msg = Detection3DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        for raw_det in detections:
            det_msg = self._make_detection_msg(raw_det)
            if det_msg is not None:
                msg.detections.append(det_msg)
        self.publisher_.publish(msg)

        self.get_logger().debug(
            f"发布检测结果: raw_count={len(detections)}, published_count={len(msg.detections)}"
        )

        if self.preview:
            detected = len(detections) > 0
            cv2.putText(
                vis,
                f"{fps_text}det={len(detections)} found={'Y' if detected else 'N'}",
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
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
            cv2.imshow("YOLO ROS2 Preview", vis)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                self.get_logger().info("收到退出按键，准备关闭节点")
                rclpy.shutdown()

    def destroy_node(self) -> None:
        try:
            if self.preview:
                cv2.destroyWindow("YOLO ROS2 Preview")
            self.runner.disconnect()
        except Exception as exc:
            self.get_logger().warning(f"关闭资源时出现异常: {exc}")
        super().destroy_node()


def main() -> int:
    # 1. 初始化：启动 ROS 2 通信层
    # 在 Humble 中，它不返回上下文对象，必须独立调用
    rclpy.init()

    # 预声明节点变量，确保 finally 块能安全访问
    node: YoloVisionNode | None = None

    try:
        # 2. 创建视觉节点
        node = YoloVisionNode()

        # 3. 自旋：进入事件处理循环，处理订阅和定时器任务
        # 这会阻塞当前线程，直到收到退出信号（如 Ctrl+C）
        rclpy.spin(node)
        
        return 0

    except KeyboardInterrupt:
        # 4. 捕获中断：处理用户按下 Ctrl+C 的情况，实现优雅退出
        return 0

    finally:
        # 5. 资源释放（核心保险）
        # 无论 spin 是正常退出还是因为报错中断，都会执行以下清理工作
        if node is not None:
            # 销毁节点，释放订阅者、发布者和定时器占用的内存
            node.destroy_node()

        # 如果 ROS 环境还处于激活状态，则彻底关闭
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    # 使用 SystemExit 包装返回值，确保向 OS 返回正确的退出状态码
    import sys
    sys.exit(main())
