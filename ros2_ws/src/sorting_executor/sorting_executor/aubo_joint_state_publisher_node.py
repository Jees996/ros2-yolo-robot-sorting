"""Read-only AUBO joint state publisher for RViz visualization."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from sorting_executor.robot_config import AuboConnectionConfig, resolve_repo_path


DEFAULT_JOINT_NAMES = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


def _as_joint_positions(value: Any) -> list[float] | None:
    if value is None:
        return None
    try:
        positions = [float(item) for item in list(value)]
    except Exception:
        return None
    if len(positions) != 6:
        return None
    return positions


def build_joint_state_msg(
    joint_names: Sequence[str],
    joint_positions: Sequence[float],
    stamp: Any,
) -> JointState:
    """Build a JointState message from six AUBO joint positions."""
    if len(joint_names) != 6:
        raise ValueError("joint_names must contain 6 names")
    if len(joint_positions) != 6:
        raise ValueError("joint_positions must contain 6 values")
    msg = JointState()
    msg.header.stamp = stamp
    msg.name = [str(name) for name in joint_names]
    msg.position = [float(value) for value in joint_positions]
    return msg


class AuboJointStatePublisherNode(Node):
    """Publish /joint_states by reading AUBO SDK state only."""

    def __init__(self) -> None:
        super().__init__("aubo_joint_state_publisher_node")
        self.declare_parameter("aubo_config_path", "aubo/control/aubo_config.json")
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)

        self.config_path = resolve_repo_path(
            str(self.get_parameter("aubo_config_path").value)
        )
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.joint_names = [
            str(name) for name in list(self.get_parameter("joint_names").value)
        ]

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self._sdk = None
        self._rpc_client = None
        self._robot_state = None
        self._connected = False
        self._logined = False

        self._connect()
        period_sec = 1.0 / max(self.publish_hz, 1e-3)
        self.timer = self.create_timer(period_sec, self._on_timer)
        self.get_logger().info(
            "aubo_joint_state_publisher_node ready: "
            f"config={self.config_path}, publish_hz={self.publish_hz:.2f}"
        )

    def _import_sdk(self):
        if self._sdk is None:
            try:
                import pyaubo_sdk  # type: ignore[import-not-found]
            except ImportError as exc:  # pragma: no cover - machine setup
                raise RuntimeError("pyaubo_sdk is unavailable") from exc
            self._sdk = pyaubo_sdk
        return self._sdk

    def _connect(self) -> None:
        config = AuboConnectionConfig.load(Path(self.config_path))
        sdk = self._import_sdk()
        self._rpc_client = sdk.RpcClient()
        self._rpc_client.connect(config.ip, config.port)
        if not self._rpc_client.hasConnected():
            raise RuntimeError(f"连接失败: {config.ip}:{config.port}")
        self._connected = True

        self._rpc_client.login(config.username, config.password)
        if not self._rpc_client.hasLogined():
            raise RuntimeError("登录失败，请检查用户名和密码")
        self._logined = True

        robot_names = self._rpc_client.getRobotNames()
        if not robot_names:
            raise RuntimeError("登录成功但未获取到机器人名称")
        robot_interface = self._rpc_client.getRobotInterface(str(robot_names[0]))
        self._robot_state = robot_interface.getRobotState()

    def _on_timer(self) -> None:
        if self._robot_state is None:
            return
        getter = getattr(self._robot_state, "getJointPositions", None)
        if not callable(getter):
            self.get_logger().warning("AUBO SDK RobotState has no getJointPositions")
            return
        try:
            raw_positions = getter()
        except Exception as exc:
            self.get_logger().warning(f"failed to read joint positions: {exc}")
            return
        positions = _as_joint_positions(raw_positions)
        if positions is None:
            self.get_logger().warning("failed to read six joint positions")
            return
        self.publisher.publish(
            build_joint_state_msg(
                self.joint_names,
                positions,
                self.get_clock().now().to_msg(),
            )
        )

    def destroy_node(self) -> None:
        if self._rpc_client is not None:
            try:
                if self._logined:
                    self._rpc_client.logout()
            except Exception:
                pass
            try:
                if self._connected:
                    self._rpc_client.disconnect()
            except Exception:
                pass
        super().destroy_node()


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AuboJointStatePublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down AUBO joint state publisher.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
