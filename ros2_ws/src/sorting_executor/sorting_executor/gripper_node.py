"""ROS2 gripper control node using AUBO SDK IO backend."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from typing import Sequence

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sorting_executor.config import DEFAULT_AUBO_CONFIG_PATH, resolve_repo_path
from sorting_executor.gripper_backend import GripperConfig, build_gripper_backend


def _parse_bool_parameter(value: object, name: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in {"true", "1", "on", "yes", "y"}:
            return True
        if normalized in {"false", "0", "off", "no", "n", ""}:
            return False
    raise ValueError(f"{name} must be bool-compatible")


class SortingGripperNode(Node):
    """Expose gripper open/close/lock/release via ROS2 services."""

    def __init__(self) -> None:
        super().__init__("sorting_gripper_node")
        self.declare_parameter("aubo_config_path", str(DEFAULT_AUBO_CONFIG_PATH))
        self.declare_parameter("dry_run", False)

        raw_config_path = str(self.get_parameter("aubo_config_path").value)
        self._config_path = resolve_repo_path(raw_config_path)
        self._dry_run = _parse_bool_parameter(
            self.get_parameter("dry_run").value,
            "dry_run",
        )
        self._gripper_config = GripperConfig.load(self._config_path)
        self._backend = build_gripper_backend(
            self._config_path,
            force_dry_run=self._dry_run,
        )
        self._ready_error: str | None = None

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(String, "/sorting/gripper/state", latched_qos)
        self._open_srv = self.create_service(
            Trigger, "/sorting/gripper/open", self._make_trigger_handler("open")
        )
        self._close_srv = self.create_service(
            Trigger, "/sorting/gripper/close", self._make_trigger_handler("close")
        )
        self._lock_srv = self.create_service(
            Trigger, "/sorting/gripper/lock", self._make_trigger_handler("lock")
        )
        self._release_srv = self.create_service(
            Trigger, "/sorting/gripper/release", self._make_trigger_handler("release")
        )

        self._warmup_backend()
        if (
            self._ready_error is None
            and self._backend.enabled
            and self._gripper_config.startup_force_all_off
        ):
            result = self._backend.execute("all_off")
            if not result.ok:
                self._ready_error = result.error or "startup all_off failed"
            else:
                self._publish_state(
                    "startup_force_all_off",
                    action="all_off",
                    result=result.to_debug_dict(),
                )
        if self._ready_error is None:
            self._publish_state(
                "backend_ready",
                result={
                    "enabled": self._backend.enabled,
                    "backend": self._backend.backend_name,
                    "dry_run": self._dry_run,
                    "config_path": str(self._config_path),
                },
            )
            self.get_logger().info(
                "sorting_gripper_node ready: "
                f"enabled={self._backend.enabled}, backend={self._backend.backend_name}, "
                f"dry_run={self._dry_run}, config={self._config_path}"
            )
        else:
            self._publish_state("backend_init_failed", error=self._ready_error)
            self.get_logger().error(
                "sorting_gripper_node failed to initialize backend: "
                f"{self._ready_error}"
            )

    def _warmup_backend(self) -> None:
        if not self._backend.enabled:
            self._ready_error = None
            return
        try:
            self._backend.ensure_ready()
        except Exception as exc:
            self._ready_error = str(exc)
            return
        self._ready_error = None

    def _publish_state(
        self,
        reason: str,
        *,
        action: str | None = None,
        result: dict | None = None,
        error: str | None = None,
    ) -> None:
        payload = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "reason": reason,
            "action": action,
            "backend": self._backend.backend_name,
            "enabled": self._backend.enabled,
            "dry_run": self._dry_run,
            "ready": self._ready_error is None,
            "ready_error": self._ready_error,
            "startup_force_all_off": self._gripper_config.startup_force_all_off,
            "result": result,
            "error": error,
            "state": self.get_state(),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.state_pub.publish(msg)

    def _make_trigger_handler(self, action: str):
        def _handler(request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
            del request

            if self._ready_error is not None:
                response.success = False
                response.message = self._ready_error
                self._publish_state("backend_not_ready", action=action, error=self._ready_error)
                return response

            result = self._backend.execute(action)
            response.success = bool(result.ok)
            response.message = (
                f"{action} succeeded" if result.ok else (result.error or f"{action} failed")
            )
            if result.ok:
                self._publish_state(
                    "action_succeeded",
                    action=action,
                    result=result.to_debug_dict(),
                )
            else:
                self._publish_state(
                    "action_failed",
                    action=action,
                    result=result.to_debug_dict(),
                    error=result.error,
                )
            return response

        return _handler

    def get_state(self) -> dict:
        """Reserved extension point for future state reporting details."""
        return self._backend.get_state()

    def destroy_node(self) -> None:
        try:
            self._backend.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SortingGripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down sorting gripper node.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
