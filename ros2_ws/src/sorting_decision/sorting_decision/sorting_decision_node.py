from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sorting_interfaces.srv import MoveTcpPose, SetGripper
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_interfaces.msg import TargetBaseArray

try:
    from rclpy import _rclpy_pybind11 as _rclpy

    RCLError = _rclpy.RCLError
except Exception:  # pragma: no cover
    RCLError = Exception


STATE_IDLE = "IDLE"
STATE_MOVE_OBSERVE = "MOVE_OBSERVE"
STATE_WAIT_TARGET = "WAIT_TARGET"
STATE_MOVE_PICK_ABOVE = "MOVE_PICK_ABOVE"
STATE_MOVE_PICK_DOWN = "MOVE_PICK_DOWN"
STATE_CLOSE_GRIPPER = "CLOSE_GRIPPER"
STATE_LIFT_UP = "LIFT_UP"
STATE_MOVE_PLACE_SAFE = "MOVE_PLACE_SAFE"
STATE_MOVE_PLACE_DOWN = "MOVE_PLACE_DOWN"
STATE_OPEN_GRIPPER = "OPEN_GRIPPER"
STATE_GRIPPER_OFF = "GRIPPER_OFF"
STATE_STOPPING = "STOPPING"
STATE_ERROR = "ERROR"


def _find_upwards(start_dir: Path, relative_path: Path) -> Path | None:
    start_dir = Path(start_dir).resolve()
    relative_path = Path(relative_path)
    for base in (start_dir, *start_dir.parents):
        candidate = base / relative_path
        if candidate.exists():
            return candidate
    return None


def _parse_bool(value: Any, default: bool = False) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    text = str(value).strip().lower()
    if text in {"1", "true", "on", "yes", "y"}:
        return True
    if text in {"0", "false", "off", "no", "n", ""}:
        return False
    return default


def _as_dict(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise RuntimeError(f"{name} must be a map/object")
    return value


def _format_pose_values(values: Sequence[float]) -> str:
    text_list: list[str] = []
    for value in values[:6]:
        text = f"{float(value):.6f}".rstrip("0").rstrip(".")
        if text == "-0":
            text = "0"
        text_list.append(text)
    return "[" + ", ".join(text_list) + "]"


def resolve_config_path(path_value: str | Path) -> Path:
    candidate = Path(path_value)
    if candidate.is_absolute():
        return candidate.resolve()

    search_relatives = (
        candidate,
        Path("ros2_ws") / candidate,
        Path("ros2_ws") / "src" / candidate,
    )

    for relative in search_relatives:
        found = _find_upwards(Path(os.getcwd()), relative)
        if found is not None:
            return found.resolve()

    for relative in search_relatives:
        found = _find_upwards(Path(__file__).resolve().parent, relative)
        if found is not None:
            return found.resolve()

    try:
        share_dir = Path(get_package_share_directory("sorting_decision"))
        if len(candidate.parts) >= 2 and candidate.parts[0] == "sorting_decision":
            share_relative = Path(*candidate.parts[1:])
        else:
            share_relative = candidate
        share_candidate = share_dir / share_relative
        if share_candidate.exists():
            return share_candidate.resolve()
    except PackageNotFoundError:
        pass

    return (Path(os.getcwd()) / candidate).resolve()


@dataclass(frozen=True)
class Pose6D:
    x: float
    y: float
    z: float
    rx: float
    ry: float
    rz: float

    def as_list(self) -> list[float]:
        return [
            float(self.x),
            float(self.y),
            float(self.z),
            float(self.rx),
            float(self.ry),
            float(self.rz),
        ]

    def text(self) -> str:
        return _format_pose_values(self.as_list())


@dataclass(frozen=True)
class TargetSnapshot:
    index: int
    class_name: str
    confidence: float
    x: float
    y: float
    z: float


class SortingDecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("sorting_decision_node")

        self.declare_parameter("config_path", "sorting_decision/config/sorting_task.yaml")
        self.declare_parameter("targets_topic", "/vision/targets_base")
        self.declare_parameter("state_topic", "/sorting/state")
        self.declare_parameter("move_tcp_service", "/arm/move_tcp_pose")
        self.declare_parameter("gripper_service", "/gripper/set_state")
        self.declare_parameter("arm_stop_service", "/arm/stop")

        self.config_path = resolve_config_path(str(self.get_parameter("config_path").value))
        self.targets_topic = str(self.get_parameter("targets_topic").value)
        self.state_topic = str(self.get_parameter("state_topic").value)
        self.move_tcp_service = str(self.get_parameter("move_tcp_service").value)
        self.gripper_service = str(self.get_parameter("gripper_service").value)
        self.arm_stop_service = str(self.get_parameter("arm_stop_service").value)

        self._load_config(self.config_path)

        self.state_pub = self.create_publisher(String, self.state_topic, 10)
        self.targets_sub = self.create_subscription(
            TargetBaseArray,
            self.targets_topic,
            self._on_targets,
            10,
        )

        self.start_once_srv = self.create_service(
            Trigger,
            "/sorting/start_once",
            self._handle_start_once,
        )
        self.start_loop_srv = self.create_service(
            Trigger,
            "/sorting/start_loop",
            self._handle_start_loop,
        )
        self.stop_srv = self.create_service(
            Trigger,
            "/sorting/stop",
            self._handle_stop,
        )

        self.move_tcp_client = self.create_client(MoveTcpPose, self.move_tcp_service)
        self.gripper_client = self.create_client(SetGripper, self.gripper_service)
        self.arm_stop_client = self.create_client(Trigger, self.arm_stop_service)

        self.targets_lock = threading.Lock()
        self.latest_targets: list[Any] = []
        self.latest_msg_seq = 0
        self.latest_receive_time = 0.0

        self.state_lock = threading.Lock()
        self.current_state = STATE_IDLE
        self.worker_thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self._shutting_down = False

        self._set_state(STATE_IDLE, force_publish=True)

        self._auto_start_done = False
        self._auto_start_timer = None
        if self.auto_start:
            self._auto_start_timer = self.create_timer(0.5, self._on_auto_start_timer)

        self.get_logger().info(
            "sorting_decision_node ready: "
            f"config={self.config_path}, targets_topic={self.targets_topic}, "
            f"state_topic={self.state_topic}, auto_start={self.auto_start}, auto_mode={self.auto_mode}"
        )

    def _load_config(self, config_path: Path) -> None:
        if not config_path.exists():
            raise RuntimeError(f"sorting config not found: {config_path}")

        with config_path.open("r", encoding="utf-8") as f:
            raw_cfg = yaml.safe_load(f)
        cfg = _as_dict(raw_cfg, "sorting_task.yaml")

        target_cfg = _as_dict(cfg.get("target", {}), "target")
        runtime_cfg = _as_dict(cfg.get("runtime", {}), "runtime")
        stability_cfg = _as_dict(cfg.get("stability", {}), "stability")
        motion_cfg = _as_dict(cfg.get("motion", {}), "motion")
        pick_area_cfg = _as_dict(cfg.get("pick_area", {}), "pick_area")
        pick_rpy_cfg = _as_dict(cfg.get("pick_rpy", {}), "pick_rpy")
        observe_pose_cfg = _as_dict(cfg.get("observe_pose", {}), "observe_pose")
        place_safe_pose_cfg = _as_dict(cfg.get("place_safe_pose", {}), "place_safe_pose")
        place_down_pose_cfg = _as_dict(cfg.get("place_down_pose", {}), "place_down_pose")
        place_area_cfg = _as_dict(cfg.get("place_area", {}), "place_area")

        self.target_class_name = str(target_cfg.get("class_name", "brake")).strip()
        self.min_confidence = float(target_cfg.get("min_confidence", 0.70))
        if not self.target_class_name:
            raise RuntimeError("target.class_name must not be empty")

        self.auto_start = _parse_bool(runtime_cfg.get("auto_start", False), default=False)
        self.auto_mode = str(runtime_cfg.get("auto_mode", "loop")).strip().lower()
        if self.auto_mode not in {"once", "loop"}:
            raise RuntimeError("runtime.auto_mode must be once or loop")

        self.stability_enabled = _parse_bool(stability_cfg.get("enabled", True), default=True)
        self.stability_sample_count = int(stability_cfg.get("sample_count", 2))
        self.stability_max_delta_m = float(stability_cfg.get("max_delta_m", 0.015))
        self.stability_wait_timeout_sec = float(stability_cfg.get("wait_timeout_sec", 6.0))
        if self.stability_sample_count < 1:
            raise RuntimeError("stability.sample_count must be >= 1")
        if self.stability_max_delta_m <= 0.0:
            raise RuntimeError("stability.max_delta_m must be > 0")
        if self.stability_wait_timeout_sec <= 0.0:
            raise RuntimeError("stability.wait_timeout_sec must be > 0")

        self.pick_approach_height = float(motion_cfg.get("pick_approach_height", 0.10))
        self.pick_down_offset = float(motion_cfg.get("pick_down_offset", 0.00))
        self.lift_height = float(motion_cfg.get("lift_height", 0.12))
        self.service_timeout_sec = float(motion_cfg.get("service_timeout_sec", 120.0))
        self.grip_delay_sec = float(motion_cfg.get("grip_delay_sec", 0.5))
        self.release_delay_sec = float(motion_cfg.get("release_delay_sec", 2.0))
        if self.service_timeout_sec <= 0.0:
            raise RuntimeError("motion.service_timeout_sec must be > 0")
        if self.grip_delay_sec < 0.0:
            raise RuntimeError("motion.grip_delay_sec must be >= 0")
        if self.release_delay_sec < 0.0:
            raise RuntimeError("motion.release_delay_sec must be >= 0")

        self.pick_area_enabled = _parse_bool(pick_area_cfg.get("enabled", False), default=False)
        self.pick_x_min = float(pick_area_cfg.get("x_min", 0.0))
        self.pick_x_max = float(pick_area_cfg.get("x_max", 0.0))
        self.pick_y_min = float(pick_area_cfg.get("y_min", 0.0))
        self.pick_y_max = float(pick_area_cfg.get("y_max", 0.0))
        self.pick_z_min = float(pick_area_cfg.get("z_min", 0.0))
        self.pick_z_max = float(pick_area_cfg.get("z_max", 0.0))

        self.pick_rx = float(pick_rpy_cfg.get("rx", -3.116944))
        self.pick_ry = float(pick_rpy_cfg.get("ry", 0.037119))
        self.pick_rz = float(pick_rpy_cfg.get("rz", -3.140370))

        self.observe_pose = self._parse_pose_cfg(observe_pose_cfg, "observe_pose")
        self.place_safe_pose = self._parse_pose_cfg(place_safe_pose_cfg, "place_safe_pose")
        self.place_down_pose = self._parse_pose_cfg(place_down_pose_cfg, "place_down_pose")

        self.place_area_enabled = _parse_bool(place_area_cfg.get("enabled", False), default=False)
        self.place_area_width_m = float(place_area_cfg.get("width_m", 0.23))

    def _parse_pose_cfg(self, pose_cfg: dict[str, Any], name: str) -> Pose6D:
        required = ("x", "y", "z", "rx", "ry", "rz")
        missing = [key for key in required if key not in pose_cfg]
        if missing:
            raise RuntimeError(f"{name} missing keys: {missing}")
        return Pose6D(
            x=float(pose_cfg["x"]),
            y=float(pose_cfg["y"]),
            z=float(pose_cfg["z"]),
            rx=float(pose_cfg["rx"]),
            ry=float(pose_cfg["ry"]),
            rz=float(pose_cfg["rz"]),
        )

    def _on_auto_start_timer(self) -> None:
        if self._auto_start_done:
            return
        self._auto_start_done = True
        if self._auto_start_timer is not None:
            self._auto_start_timer.cancel()
        ok, msg = self._start_worker(self.auto_mode, source="auto_start")
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(f"auto_start skipped: {msg}")

    def _on_targets(self, msg: TargetBaseArray) -> None:
        with self.targets_lock:
            self.latest_targets = list(msg.targets)
            self.latest_msg_seq += 1
            self.latest_receive_time = time.monotonic()

    def _set_state(self, state: str, force_publish: bool = False) -> None:
        changed = False
        with self.state_lock:
            if force_publish or self.current_state != state:
                self.current_state = state
                changed = True
        if not changed:
            return
        msg = String()
        msg.data = state
        self.state_pub.publish(msg)
        self.get_logger().info(f"state -> {state}")

    def _get_state(self) -> str:
        with self.state_lock:
            return self.current_state

    def _start_worker(self, mode: str, source: str) -> tuple[bool, str]:
        mode = mode.strip().lower()
        if mode not in {"once", "loop"}:
            return False, f"unsupported mode: {mode}"

        with self.state_lock:
            if self.current_state != STATE_IDLE:
                return False, f"busy: current state is {self.current_state}"
            if self.worker_thread is not None and self.worker_thread.is_alive():
                return False, "worker already running"
            self.stop_event.clear()
            self.worker_thread = threading.Thread(
                target=self._worker_main,
                args=(mode,),
                daemon=True,
                name="sorting_decision_worker",
            )
            self.worker_thread.start()
        return True, f"start_{mode} accepted ({source})"

    def _handle_start_once(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        _ = request
        ok, msg = self._start_worker("once", source="/sorting/start_once")
        response.success = ok
        response.message = "start_once accepted" if ok else msg
        return response

    def _handle_start_loop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        _ = request
        ok, msg = self._start_worker("loop", source="/sorting/start_loop")
        response.success = ok
        response.message = "start_loop accepted" if ok else msg
        return response

    def _handle_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        _ = request
        self.stop_event.set()
        self._set_state(STATE_STOPPING)

        timeout = min(3.0, self.service_timeout_sec)
        arm_ok, arm_msg = self.call_trigger_service(
            self.arm_stop_client,
            self.arm_stop_service,
            timeout_sec=timeout,
            allow_stop_interrupt=False,
        )
        if not arm_ok:
            self.get_logger().warning(f"/sorting/stop arm_stop failed: {arm_msg}")

        off_ok, off_msg = self.call_gripper(
            "off",
            timeout_sec=timeout,
            allow_stop_interrupt=False,
        )
        if not off_ok:
            self.get_logger().warning(f"/sorting/stop gripper off failed: {off_msg}")

        response.success = True
        response.message = "stop requested"
        return response

    def _worker_main(self, mode: str) -> None:
        had_error = False
        try:
            if mode == "once":
                ok, reason = self._run_pick_place_once()
                if not ok and reason not in {"stopped", "target_timeout"}:
                    had_error = True
                    self._set_state(STATE_ERROR)
                    self.get_logger().error(f"start_once failed: {reason}")
                elif reason == "target_timeout":
                    self.get_logger().warning("start_once target timeout, back to IDLE")
            else:
                while not self.stop_event.is_set():
                    ok, reason = self._run_pick_place_once()
                    if self.stop_event.is_set():
                        break
                    if ok:
                        continue
                    if reason == "target_timeout":
                        self.get_logger().warning("loop target timeout, keep waiting next round")
                        continue
                    if reason == "stopped":
                        break
                    had_error = True
                    self._set_state(STATE_ERROR)
                    self.get_logger().error(f"start_loop failed: {reason}")
                    break
        except Exception as exc:
            had_error = True
            self._set_state(STATE_ERROR)
            self.get_logger().error(f"worker fatal error: {exc}")
        finally:
            if self.stop_event.is_set() or had_error:
                self._best_effort_stop_and_off("worker exit")
            self.stop_event.clear()
            self._set_state(STATE_IDLE)
            with self.state_lock:
                self.worker_thread = None

    def _run_pick_place_once(self) -> tuple[bool, str]:
        ok, msg = self._step_move(STATE_MOVE_OBSERVE, self.observe_pose, "observe_pose")
        if not ok:
            self.get_logger().warning(f"move to observe_pose failed at cycle start: {msg}")
            return False, msg

        if self.stop_event.is_set():
            return False, "stopped"

        self._set_state(STATE_WAIT_TARGET)
        old_seq = self._snapshot_latest_seq()
        stable_ok, stable_target, stable_reason = self.wait_stable_target(old_seq)
        if not stable_ok:
            return False, stable_reason
        if stable_target is None:
            return False, "target_timeout"

        self.get_logger().info(
            "stable target selected: "
            f"class={stable_target.class_name}, conf={stable_target.confidence:.4f}, "
            f"xyz=({stable_target.x:.6f}, {stable_target.y:.6f}, {stable_target.z:.6f})"
        )

        ok, msg = self._step_gripper(STATE_OPEN_GRIPPER, "open", self.release_delay_sec)
        if not ok:
            return False, msg

        pick_above = Pose6D(
            x=stable_target.x,
            y=stable_target.y,
            z=stable_target.z + self.pick_approach_height,
            rx=self.pick_rx,
            ry=self.pick_ry,
            rz=self.pick_rz,
        )
        ok, msg = self._step_move(STATE_MOVE_PICK_ABOVE, pick_above, "pick_above_pose")
        if not ok:
            return False, msg

        pick_down = Pose6D(
            x=stable_target.x,
            y=stable_target.y,
            z=stable_target.z + self.pick_down_offset,
            rx=self.pick_rx,
            ry=self.pick_ry,
            rz=self.pick_rz,
        )
        ok, msg = self._step_move(STATE_MOVE_PICK_DOWN, pick_down, "pick_down_pose")
        if not ok:
            return False, msg

        ok, msg = self._step_gripper(STATE_CLOSE_GRIPPER, "close", self.grip_delay_sec)
        if not ok:
            return False, msg

        lift_pose = Pose6D(
            x=stable_target.x,
            y=stable_target.y,
            z=stable_target.z + self.lift_height,
            rx=self.pick_rx,
            ry=self.pick_ry,
            rz=self.pick_rz,
        )
        ok, msg = self._step_move(STATE_LIFT_UP, lift_pose, "lift_pose")
        if not ok:
            return False, msg

        ok, msg = self._step_move(STATE_MOVE_PLACE_SAFE, self.place_safe_pose, "place_safe_pose")
        if not ok:
            return False, msg

        ok, msg = self._step_move(STATE_MOVE_PLACE_DOWN, self.place_down_pose, "place_down_pose")
        if not ok:
            return False, msg

        ok, msg = self._step_gripper(STATE_OPEN_GRIPPER, "open", self.release_delay_sec)
        if not ok:
            return False, msg

        ok, msg = self._step_gripper(STATE_GRIPPER_OFF, "off", 0.0)
        if not ok:
            return False, msg

        ok, msg = self._step_move(STATE_MOVE_PLACE_SAFE, self.place_safe_pose, "place_safe_pose")
        if not ok:
            return False, msg

        ok, msg = self._step_move(STATE_MOVE_OBSERVE, self.observe_pose, "observe_pose")
        if not ok:
            self.get_logger().warning(f"move back to observe_pose failed at cycle end: {msg}")
            return False, msg

        return True, "ok"

    def _step_move(self, state: str, pose: Pose6D, pose_name: str) -> tuple[bool, str]:
        if self.stop_event.is_set():
            return False, "stopped"
        self._set_state(state)
        self.get_logger().info(f"{state}: call move_tcp_pose {pose_name} {pose.text()}")
        ok, msg = self.call_move_tcp_pose(
            pose,
            pose_name=pose_name,
            timeout_sec=self.service_timeout_sec,
            allow_stop_interrupt=True,
        )
        if not ok:
            if self.stop_event.is_set():
                return False, "stopped"
            return False, f"{state} failed: {msg}"
        self.get_logger().info(f"{state}: move_tcp_pose success, message={msg}")
        if self.stop_event.is_set():
            return False, "stopped"
        return True, "ok"

    def _step_gripper(self, state: str, command: str, delay_sec: float) -> tuple[bool, str]:
        if self.stop_event.is_set():
            return False, "stopped"
        self._set_state(state)
        self.get_logger().info(f"{state}: call gripper command={command}")
        ok, msg = self.call_gripper(
            command,
            timeout_sec=self.service_timeout_sec,
            allow_stop_interrupt=(command != "off"),
        )
        if not ok:
            if self.stop_event.is_set():
                return False, "stopped"
            return False, f"{state} failed: {msg}"
        self.get_logger().info(f"{state}: gripper success, message={msg}")
        if delay_sec > 0.0:
            if not self._sleep_with_stop(delay_sec):
                return False, "stopped"
        return True, "ok"

    def _sleep_with_stop(self, duration_sec: float) -> bool:
        if duration_sec <= 0.0:
            return True
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return False
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
        return not self.stop_event.is_set()

    def _snapshot_latest_seq(self) -> int:
        with self.targets_lock:
            return int(self.latest_msg_seq)

    def _snapshot_after_seq(
        self, after_seq: int, deadline_monotonic: float
    ) -> tuple[bool, int, list[Any]]:
        while time.monotonic() < deadline_monotonic:
            if self.stop_event.is_set():
                return False, after_seq, []
            with self.targets_lock:
                seq = int(self.latest_msg_seq)
                targets = list(self.latest_targets)
            if seq > after_seq:
                return True, seq, targets
            time.sleep(0.05)
        return False, after_seq, []

    def _select_best_target(self, targets: Sequence[Any]) -> TargetSnapshot | None:
        best: TargetSnapshot | None = None
        for target in targets:
            class_name = str(getattr(target, "class_name", "")).strip()
            confidence = float(getattr(target, "confidence", 0.0))
            if class_name != self.target_class_name:
                continue
            if confidence < self.min_confidence:
                continue

            base_point = getattr(target, "base_point", None)
            if base_point is None:
                continue
            x = float(getattr(base_point, "x", 0.0))
            y = float(getattr(base_point, "y", 0.0))
            z = float(getattr(base_point, "z", 0.0))

            if self.pick_area_enabled:
                if not (self.pick_x_min <= x <= self.pick_x_max):
                    continue
                if not (self.pick_y_min <= y <= self.pick_y_max):
                    continue
                if not (self.pick_z_min <= z <= self.pick_z_max):
                    continue

            snapshot = TargetSnapshot(
                index=int(getattr(target, "index", 0)),
                class_name=class_name,
                confidence=confidence,
                x=x,
                y=y,
                z=z,
            )
            if best is None or snapshot.confidence > best.confidence:
                best = snapshot
        return best

    def wait_stable_target(
        self, old_seq: int
    ) -> tuple[bool, TargetSnapshot | None, str]:
        deadline = time.monotonic() + self.stability_wait_timeout_sec
        last_seq = int(old_seq)
        prev: TargetSnapshot | None = None
        stable_count = 0

        while time.monotonic() < deadline:
            if self.stop_event.is_set():
                return False, None, "stopped"

            got_new, new_seq, targets = self._snapshot_after_seq(last_seq, deadline)
            if not got_new:
                if self.stop_event.is_set():
                    return False, None, "stopped"
                return False, None, "target_timeout"
            last_seq = new_seq

            current = self._select_best_target(targets)
            if current is None:
                prev = None
                stable_count = 0
                self.get_logger().info("wait_target: no valid target in this frame")
                continue

            if (not self.stability_enabled) or self.stability_sample_count <= 1:
                return True, current, "ok"

            if prev is None:
                prev = current
                stable_count = 1
                self.get_logger().info(
                    "wait_target: first sample "
                    f"xyz=({current.x:.6f}, {current.y:.6f}, {current.z:.6f})"
                )
                continue

            delta = math.sqrt(
                (current.x - prev.x) ** 2
                + (current.y - prev.y) ** 2
                + (current.z - prev.z) ** 2
            )
            self.get_logger().info(
                "wait_target: delta="
                f"{delta:.6f} m (threshold={self.stability_max_delta_m:.6f} m)"
            )

            if delta <= self.stability_max_delta_m:
                stable_count += 1
                if stable_count >= self.stability_sample_count:
                    averaged = TargetSnapshot(
                        index=current.index,
                        class_name=current.class_name,
                        confidence=max(current.confidence, prev.confidence),
                        x=(current.x + prev.x) * 0.5,
                        y=(current.y + prev.y) * 0.5,
                        z=(current.z + prev.z) * 0.5,
                    )
                    return True, averaged, "ok"
                prev = current
            else:
                prev = current
                stable_count = 1

        return False, None, "target_timeout"

    def wait_for_service_available(
        self,
        client: Any,
        service_name: str,
        timeout_sec: float,
        allow_stop_interrupt: bool = True,
    ) -> tuple[bool, str]:
        if self._shutting_down:
            return False, f"{service_name} skipped: node is shutting down"
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while time.monotonic() < deadline:
            if self._shutting_down or not rclpy.ok():
                return False, f"{service_name} skipped: context is shutting down"
            if allow_stop_interrupt and self.stop_event.is_set():
                return False, f"{service_name} wait interrupted by stop_event"
            remaining = max(0.0, deadline - time.monotonic())
            try:
                if client.wait_for_service(timeout_sec=min(0.2, remaining)):
                    return True, "ok"
            except RCLError as exc:
                return False, f"{service_name} wait failed: {exc}"
        return False, f"{service_name} unavailable within {timeout_sec:.2f}s"

    def _wait_future_result(
        self,
        future: Any,
        name: str,
        timeout_sec: float,
        allow_stop_interrupt: bool = True,
    ) -> tuple[bool, Any, str]:
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while not future.done():
            if allow_stop_interrupt and self.stop_event.is_set():
                return False, None, f"{name} interrupted by stop_event"
            if time.monotonic() >= deadline:
                return False, None, f"{name} timeout after {timeout_sec:.2f}s"
            time.sleep(0.01)
        try:
            result = future.result()
        except Exception as exc:
            return False, None, f"{name} exception: {exc}"
        return True, result, "ok"

    def call_trigger_service(
        self,
        client: Any,
        service_name: str,
        timeout_sec: float,
        allow_stop_interrupt: bool = True,
    ) -> tuple[bool, str]:
        ready, reason = self.wait_for_service_available(
            client,
            service_name,
            timeout_sec,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        if not ready:
            return False, reason

        future = client.call_async(Trigger.Request())
        ok, response, reason = self._wait_future_result(
            future,
            service_name,
            timeout_sec,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        if not ok:
            return False, reason
        success = bool(getattr(response, "success", False))
        message = str(getattr(response, "message", ""))
        if not success:
            self.get_logger().warning(
                f"service {service_name} failed: success={success}, message={message}"
            )
            return False, message or f"{service_name} returned success=false"
        self.get_logger().info(
            f"service {service_name} success: success={success}, message={message}"
        )
        return True, message or "ok"

    def call_gripper(
        self,
        command: str,
        timeout_sec: float | None = None,
        allow_stop_interrupt: bool = True,
    ) -> tuple[bool, str]:
        timeout = self.service_timeout_sec if timeout_sec is None else float(timeout_sec)
        service_name = self.gripper_service
        ready, reason = self.wait_for_service_available(
            self.gripper_client,
            service_name,
            timeout,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        if not ready:
            return False, reason

        req = SetGripper.Request()
        req.command = str(command)
        future = self.gripper_client.call_async(req)
        ok, response, reason = self._wait_future_result(
            future,
            f"{service_name} command={req.command}",
            timeout,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        if not ok:
            return False, reason
        success = bool(getattr(response, "success", False))
        message = str(getattr(response, "message", ""))
        if not success:
            self.get_logger().warning(
                f"service {service_name} failed: command={req.command}, "
                f"success={success}, message={message}"
            )
            return False, message or f"{service_name} returned success=false"
        self.get_logger().info(
            f"service {service_name} success: command={req.command}, "
            f"success={success}, message={message}"
        )
        return True, message or "ok"

    def call_move_tcp_pose(
        self,
        pose: Pose6D,
        pose_name: str,
        timeout_sec: float | None = None,
        allow_stop_interrupt: bool = True,
    ) -> tuple[bool, str]:
        timeout = self.service_timeout_sec if timeout_sec is None else float(timeout_sec)
        service_name = self.move_tcp_service

        ready, reason = self.wait_for_service_available(
            self.move_tcp_client,
            service_name,
            timeout,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        if not ready:
            return False, reason

        self.get_logger().info(f"move request {pose_name} (TCP pose): {pose.text()}")
        req = MoveTcpPose.Request()
        req.x = float(pose.x)
        req.y = float(pose.y)
        req.z = float(pose.z)
        req.rx = float(pose.rx)
        req.ry = float(pose.ry)
        req.rz = float(pose.rz)

        t0 = time.monotonic()
        future = self.move_tcp_client.call_async(req)
        ok, response, reason = self._wait_future_result(
            future,
            f"{service_name} {pose_name}",
            timeout,
            allow_stop_interrupt=allow_stop_interrupt,
        )
        elapsed_sec = time.monotonic() - t0
        if not ok:
            self.get_logger().warning(
                f"service {service_name} wait result: action={pose_name}, "
                f"elapsed_sec={elapsed_sec:.3f}, timeout_sec={timeout:.3f}, "
                f"tcp_pose={pose.text()}, reason={reason}"
            )
            if "timeout after" in reason:
                self.get_logger().warning(
                    f"{service_name} action={pose_name} timed out in sorting_decision "
                    f"(elapsed_sec={elapsed_sec:.3f}, timeout_sec={timeout:.3f}, tcp_pose={pose.text()}); "
                    "this is sorting_decision waiting for /arm/move_tcp_pose service response timeout, "
                    "it does not necessarily mean arm_executor motion failure"
                )
            return False, reason
        success = bool(getattr(response, "success", False))
        message = str(getattr(response, "message", ""))
        if not success:
            self.get_logger().warning(
                f"service {service_name} failed: action={pose_name}, "
                f"elapsed_sec={elapsed_sec:.3f}, timeout_sec={timeout:.3f}, "
                f"success={success}, message={message}"
            )
            return False, message or f"{service_name} returned success=false"
        self.get_logger().info(
            f"service {service_name} success: action={pose_name}, "
            f"elapsed_sec={elapsed_sec:.3f}, timeout_sec={timeout:.3f}, "
            f"success={success}, message={message}"
        )
        return True, message or "ok"

    def _best_effort_stop_and_off(self, reason: str) -> None:
        if self._shutting_down or not rclpy.ok():
            self.get_logger().warning(
                f"best effort stop/off skipped during shutdown: {reason}"
            )
            return
        timeout = min(2.0, self.service_timeout_sec)
        self.get_logger().warning(f"best effort stop/off: {reason}")
        arm_ok, arm_msg = self.call_trigger_service(
            self.arm_stop_client,
            self.arm_stop_service,
            timeout_sec=timeout,
            allow_stop_interrupt=False,
        )
        if not arm_ok:
            self.get_logger().warning(f"best effort arm_stop failed: {arm_msg}")
        off_ok, off_msg = self.call_gripper(
            "off",
            timeout_sec=timeout,
            allow_stop_interrupt=False,
        )
        if not off_ok:
            self.get_logger().warning(f"best effort gripper off failed: {off_msg}")

    def destroy_node(self) -> bool:
        self._shutting_down = True
        self.stop_event.set()
        worker: threading.Thread | None
        with self.state_lock:
            worker = self.worker_thread
        if worker is not None and worker.is_alive():
            worker.join(timeout=2.0)
        try:
            self._best_effort_stop_and_off("node destroy")
        except Exception as exc:
            self.get_logger().warning(f"destroy cleanup exception: {exc}")
        return super().destroy_node()


def main(args: Sequence[str] | None = None) -> int:
    rclpy.init(args=args)
    node: SortingDecisionNode | None = None
    executor: MultiThreadedExecutor | None = None
    exit_code = 0
    try:
        node = SortingDecisionNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        if node is not None:
            node._shutting_down = True
            node.stop_event.set()
            node.get_logger().warning("KeyboardInterrupt received, stopping sorting_decision_node")
    except Exception as exc:
        exit_code = 1
        if node is not None:
            node.get_logger().error(f"node fatal error: {exc}")
        else:
            print(f"[sorting_decision_node] fatal error: {exc}", flush=True)
    finally:
        if node is not None:
            node._shutting_down = True
            node.stop_event.set()
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except TypeError:
                executor.shutdown()
            except Exception:
                pass
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
