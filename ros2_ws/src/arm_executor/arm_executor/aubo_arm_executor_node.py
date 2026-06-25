from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sorting_interfaces.srv import MoveAbove, MoveTcpPose
from std_srvs.srv import Trigger


def _find_upwards(start_dir: Path, relative_path: Path) -> Path | None:
    start_dir = Path(start_dir).resolve()
    relative_path = Path(relative_path)
    for base in (start_dir, *start_dir.parents):
        candidate = base / relative_path
        if candidate.exists():
            return candidate
    return None


def resolve_repo_path(path_value: str | Path) -> Path:
    candidate = Path(path_value)
    if candidate.is_absolute():
        return candidate.resolve()

    search_relatives = (
        candidate,
        Path("src") / candidate,
        Path("ros2_ws") / "src" / candidate,
    )
    for relative in search_relatives:
        found = _find_upwards(Path(os.getcwd()), relative)
        if found is not None:
            return found.resolve()
        found = _find_upwards(Path(__file__).resolve().parent, relative)
        if found is not None:
            return found.resolve()
    return (Path(os.getcwd()) / candidate).resolve()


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


def format_tcp_pose(pose: Sequence[float]) -> str:
    values = []
    for value in pose[:6]:
        text = f"{float(value):.6f}".rstrip("0").rstrip(".")
        if text == "-0":
            text = "0"
        values.append(text)
    return "[" + ", ".join(values) + "]"


@dataclass(frozen=True)
class MotionConfig:
    speed_fraction: float
    move_line_speed: float
    move_line_acc: float
    wait_timeout_sec: float


@dataclass(frozen=True)
class AuboSdkConfig:
    model: str
    ip: str
    port: int
    username: str
    password: str
    motion: MotionConfig

    @classmethod
    def load(cls, config_path: str | Path) -> "AuboSdkConfig":
        path = Path(config_path).resolve()
        with path.open("r", encoding="utf-8") as f:
            config_dict = json.load(f)

        robot_cfg = config_dict.get("robot", {}) if isinstance(config_dict, dict) else {}
        motion_cfg = config_dict.get("motion", {}) if isinstance(config_dict, dict) else {}
        if not isinstance(robot_cfg, dict):
            robot_cfg = {}
        if not isinstance(motion_cfg, dict):
            motion_cfg = {}

        port_value = robot_cfg.get("port", robot_cfg.get("rpc_port", 30004))
        motion = MotionConfig(
            speed_fraction=float(motion_cfg.get("speed_fraction", 0.2)),
            move_line_speed=float(motion_cfg.get("move_line_speed", 0.2)),
            move_line_acc=float(motion_cfg.get("move_line_acc", 0.1)),
            wait_timeout_sec=float(motion_cfg.get("wait_timeout_sec", 45.0)),
        )
        return cls(
            model=str(robot_cfg.get("model", "aubo_i10H")),
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=int(port_value),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
            motion=motion,
        )


class AuboArmExecutorNode(Node):
    def __init__(self) -> None:
        super().__init__("aubo_arm_executor_node")

        self.declare_parameter("aubo_config_path", "aubo/control/aubo_config.json")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("service_name", "/arm/move_above")
        self.declare_parameter("strict_wait_arrival", False)
        self.declare_parameter("skip_near_target", True)
        self.declare_parameter("near_position_epsilon_m", 0.008)
        self.declare_parameter("near_rotation_epsilon_rad", 0.03)
        self.declare_parameter("post_stop_settle_sec", 0.5)

        self.declare_parameter("default_approach_height", 0.10)
        self.declare_parameter("default_rx", -3.116944)
        self.declare_parameter("default_ry", 0.037119)
        self.declare_parameter("default_rz", -3.140370)

        self.declare_parameter("test_x", 0.349688)
        self.declare_parameter("test_y", -0.842945)
        self.declare_parameter("test_z", 0.562879)

        self.declare_parameter("workspace_x_min", 0.10)
        self.declare_parameter("workspace_x_max", 0.90)
        self.declare_parameter("workspace_y_min", -1.00)
        self.declare_parameter("workspace_y_max", 0.20)
        self.declare_parameter("workspace_z_min", 0.05)
        self.declare_parameter("workspace_z_max", 0.90)

        self.aubo_config_path = resolve_repo_path(
            str(self.get_parameter("aubo_config_path").value)
        )
        self.dry_run = _parse_bool(self.get_parameter("dry_run").value, default=True)
        self.service_name = str(self.get_parameter("service_name").value)
        self.strict_wait_arrival = _parse_bool(
            self.get_parameter("strict_wait_arrival").value, default=False
        )
        self.skip_near_target = _parse_bool(
            self.get_parameter("skip_near_target").value, default=True
        )
        self.near_position_epsilon_m = float(
            self.get_parameter("near_position_epsilon_m").value
        )
        self.near_rotation_epsilon_rad = float(
            self.get_parameter("near_rotation_epsilon_rad").value
        )
        self.post_stop_settle_sec = float(self.get_parameter("post_stop_settle_sec").value)

        self.default_approach_height = float(
            self.get_parameter("default_approach_height").value
        )
        self.default_rx = float(self.get_parameter("default_rx").value)
        self.default_ry = float(self.get_parameter("default_ry").value)
        self.default_rz = float(self.get_parameter("default_rz").value)

        self.test_x = float(self.get_parameter("test_x").value)
        self.test_y = float(self.get_parameter("test_y").value)
        self.test_z = float(self.get_parameter("test_z").value)

        self.workspace_x_min = float(self.get_parameter("workspace_x_min").value)
        self.workspace_x_max = float(self.get_parameter("workspace_x_max").value)
        self.workspace_y_min = float(self.get_parameter("workspace_y_min").value)
        self.workspace_y_max = float(self.get_parameter("workspace_y_max").value)
        self.workspace_z_min = float(self.get_parameter("workspace_z_min").value)
        self.workspace_z_max = float(self.get_parameter("workspace_z_max").value)

        if self.default_approach_height <= 0.0:
            raise ValueError("default_approach_height must be > 0")
        if self.near_position_epsilon_m < 0.0:
            raise ValueError("near_position_epsilon_m must be >= 0")
        if self.near_rotation_epsilon_rad < 0.0:
            raise ValueError("near_rotation_epsilon_rad must be >= 0")
        if self.post_stop_settle_sec < 0.0:
            raise ValueError("post_stop_settle_sec must be >= 0")

        self._sdk = None
        self._rpc_client = None
        self._mc = None
        self._rc = None
        self._connected = False
        self._logined = False
        self._robot_name: str | None = None
        self._config: AuboSdkConfig | None = None
        self._last_stop_time: float | None = None
        self.callback_group = ReentrantCallbackGroup()

        self.get_logger().info(
            "arm executor mode: "
            f"{'dry_run' if self.dry_run else 'sdk'}, service={self.service_name}"
        )
        self.get_logger().info(f"strict_wait_arrival={self.strict_wait_arrival}")
        self.get_logger().info(
            "near-target skip: "
            f"enabled={self.skip_near_target}, "
            f"pos_eps={self.near_position_epsilon_m}, "
            f"rot_eps={self.near_rotation_epsilon_rad}, "
            f"post_stop_settle_sec={self.post_stop_settle_sec}"
        )
        self.get_logger().info(
            "TCP default RPY(rad): "
            f"rx={self.default_rx}, ry={self.default_ry}, rz={self.default_rz}"
        )
        self.get_logger().info(
            "TCP test reference only (not overriding service request): "
            f"[{self.test_x}, {self.test_y}, {self.test_z}, "
            f"{self.default_rx}, {self.default_ry}, {self.default_rz}]"
        )

        if not self.dry_run:
            self.connect_robot()

        self._service = self.create_service(
            MoveAbove,
            self.service_name,
            self.handle_move_above,
            callback_group=self.callback_group,
        )
        self._move_tcp_pose_service = self.create_service(
            MoveTcpPose,
            "/arm/move_tcp_pose",
            self.handle_move_tcp_pose,
            callback_group=self.callback_group,
        )
        self._stop_service = self.create_service(
            Trigger,
            "/arm/stop",
            self.handle_stop,
            callback_group=self.callback_group,
        )
        self.get_logger().info(f"service ready: {self.service_name}")
        self.get_logger().info("service ready: /arm/move_tcp_pose")
        self.get_logger().info("service ready: /arm/stop")

    def _import_sdk(self):
        if self._sdk is not None:
            return self._sdk
        try:
            import pyaubo_sdk  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError("pyaubo_sdk is unavailable") from exc
        self._sdk = pyaubo_sdk
        return self._sdk

    def connect_robot(self) -> None:
        if self._logined and self._mc is not None:
            return

        self._config = AuboSdkConfig.load(self.aubo_config_path)
        sdk = self._import_sdk()
        self._rpc_client = sdk.RpcClient()

        timeout_ms = int(max(1000, (self._config.motion.wait_timeout_sec + 2.0) * 1000))
        try:
            self._rpc_client.setRequestTimeout(timeout_ms)
        except Exception:
            pass

        self._rpc_client.connect(self._config.ip, self._config.port)
        if not self._rpc_client.hasConnected():
            raise RuntimeError(f"连接失败: {self._config.ip}:{self._config.port}")
        self._connected = True

        self._rpc_client.login(self._config.username, self._config.password)
        if not self._rpc_client.hasLogined():
            raise RuntimeError("登录失败，请检查用户名和密码")
        self._logined = True

        robot_names = self._rpc_client.getRobotNames()
        if not robot_names:
            raise RuntimeError("登录成功但未获取到机器人名称")

        self._robot_name = str(robot_names[0])
        robot_interface = self._rpc_client.getRobotInterface(self._robot_name)
        self._mc = robot_interface.getMotionControl()
        self._rc = robot_interface.getRobotConfig()
        if self._mc is None:
            raise RuntimeError("无法获取 MotionControl 接口")

        try:
            self._rpc_client.getRuntimeMachine().start()
            time.sleep(0.2)
        except Exception:
            pass

        try:
            if self._rc is not None:
                self._mc.setSpeedFraction(float(self._config.motion.speed_fraction))
        except Exception:
            # 速度比例设置失败不阻断主流程
            pass

        self.get_logger().info(f"robot connected: {self._robot_name}")

    def disconnect_robot(self) -> None:
        if self._rpc_client is None:
            return
        try:
            if self._logined:
                self._rpc_client.logout()
        except Exception as exc:
            self.get_logger().warning(f"logout exception: {exc}")
        try:
            if self._connected:
                self._rpc_client.disconnect()
        except Exception as exc:
            self.get_logger().warning(f"disconnect exception: {exc}")

        self._connected = False
        self._logined = False
        self._robot_name = None
        self._rpc_client = None
        self._mc = None
        self._rc = None

    def _workspace_ok(self, x: float, y: float, z: float) -> tuple[bool, str]:
        if not (self.workspace_x_min <= x <= self.workspace_x_max):
            return (
                False,
                f"x={x:.6f} out of [{self.workspace_x_min:.6f}, {self.workspace_x_max:.6f}]",
            )
        if not (self.workspace_y_min <= y <= self.workspace_y_max):
            return (
                False,
                f"y={y:.6f} out of [{self.workspace_y_min:.6f}, {self.workspace_y_max:.6f}]",
            )
        if not (self.workspace_z_min <= z <= self.workspace_z_max):
            return (
                False,
                f"z={z:.6f} out of [{self.workspace_z_min:.6f}, {self.workspace_z_max:.6f}]",
            )
        return True, "ok"

    def _coerce_pose6(self, pose_value: Any) -> list[float] | None:
        if pose_value is None:
            return None

        if isinstance(pose_value, (list, tuple)):
            if len(pose_value) < 6:
                return None
            try:
                return [float(pose_value[i]) for i in range(6)]
            except Exception:
                return None

        try:
            sequence = list(pose_value)
            if len(sequence) >= 6:
                return [float(sequence[i]) for i in range(6)]
        except Exception:
            pass

        attr_keys = ("x", "y", "z", "rx", "ry", "rz")
        if all(hasattr(pose_value, key) for key in attr_keys):
            try:
                return [float(getattr(pose_value, key)) for key in attr_keys]
            except Exception:
                return None
        return None

    def _get_current_tcp_pose(self) -> list[float] | None:
        if self._rpc_client is None or self._robot_name is None:
            return None

        try:
            robot_interface = self._rpc_client.getRobotInterface(self._robot_name)
            robot_state = robot_interface.getRobotState()
        except Exception as exc:
            self.get_logger().warning(f"getRobotState failed when reading current tcp pose: {exc}")
            return None

        for method_name in (
            "getTcpPose",
            "getActualTcpPose",
            "getActualTCPPose",
            "getTcpTargetPose",
        ):
            method = getattr(robot_state, method_name, None)
            if not callable(method):
                continue
            try:
                raw_pose = method()
            except Exception as exc:
                self.get_logger().warning(f"{method_name} failed when reading current tcp pose: {exc}")
                continue

            parsed_pose = self._coerce_pose6(raw_pose)
            if parsed_pose is not None:
                return parsed_pose
            self.get_logger().warning(
                f"{method_name} returned unreadable tcp pose: {raw_pose}"
            )
        return None

    def _compute_pose_deltas(
        self, current_tcp_pose: Sequence[float], target_tcp_pose: Sequence[float]
    ) -> tuple[float, float]:
        dx = float(current_tcp_pose[0]) - float(target_tcp_pose[0])
        dy = float(current_tcp_pose[1]) - float(target_tcp_pose[1])
        dz = float(current_tcp_pose[2]) - float(target_tcp_pose[2])
        drx = float(current_tcp_pose[3]) - float(target_tcp_pose[3])
        dry = float(current_tcp_pose[4]) - float(target_tcp_pose[4])
        drz = float(current_tcp_pose[5]) - float(target_tcp_pose[5])
        position_delta = (dx * dx + dy * dy + dz * dz) ** 0.5
        rotation_delta = max(abs(drx), abs(dry), abs(drz))
        return position_delta, rotation_delta

    def _wait_post_stop_settle_if_needed(self) -> None:
        if self.post_stop_settle_sec <= 0.0:
            return
        if self._last_stop_time is None:
            return
        elapsed = time.monotonic() - self._last_stop_time
        if elapsed >= self.post_stop_settle_sec:
            return
        remaining = self.post_stop_settle_sec - elapsed
        self.get_logger().info(
            f"post-stop settle active: elapsed={elapsed:.3f}s, waiting {remaining:.3f}s before moveLine"
        )
        time.sleep(remaining)

    def _wait_arrival(self, timeout_sec: float) -> tuple[bool, str]:
        if self._mc is None:
            return False, "MotionControl unavailable"

        poll_sec = 0.05
        t0 = time.monotonic()
        started = False
        last_exec = -1
        start_wait = min(0.6, max(0.2, timeout_sec))

        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= start_wait:
                break
            try:
                exec_id = int(self._mc.getExecId())
            except Exception:
                exec_id = -1
            last_exec = exec_id
            if exec_id != -1:
                started = True
                break
            time.sleep(poll_sec)

        if not started:
            msg = "motion assumed done (no exec id observed)"
            self.get_logger().warning(msg)
            if self.strict_wait_arrival:
                return False, "no exec id observed (strict_wait_arrival=true)"
            return True, msg

        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= timeout_sec:
                return False, f"wait arrival timeout: {timeout_sec}s, last_exec={last_exec}"
            try:
                exec_id = int(self._mc.getExecId())
            except Exception:
                exec_id = -1
            last_exec = exec_id
            if exec_id == -1:
                return True, "arrived"
            time.sleep(poll_sec)

    def execute_move_line(self, tcp_pose: Sequence[float]) -> tuple[bool, str]:
        if self._mc is None or self._config is None:
            return False, "SDK not connected"

        pose = [float(v) for v in tcp_pose[:6]]
        t0 = time.monotonic()

        while True:
            try:
                ret = int(
                    self._mc.moveLine(
                        pose,
                        float(self._config.motion.move_line_speed),
                        float(self._config.motion.move_line_acc),
                        0,
                        0,
                    )
                )
            except Exception as exc:
                return False, f"moveLine exception: {exc}"

            if ret == 2:
                if time.monotonic() - t0 > 2.0:
                    return False, "motion queue full(timeout while retrying)"
                time.sleep(0.05)
                continue
            if ret != 0:
                return False, f"moveLine returned error code: {ret}"
            break

        return self._wait_arrival(float(self._config.motion.wait_timeout_sec))

    def safe_stop_motion(self, reason: str = "") -> None:
        # 非急停的软件停止流程；不能替代实体急停按钮。
        if self.dry_run:
            return
        if self._mc is None:
            return

        msg_reason = f", reason={reason}" if reason else ""
        self.get_logger().warning(f"try safe stop motion{msg_reason}")
        any_stop_ok = False

        stop_move_ok = False
        for args in ((False, False), (True, False), (False, True), (True, True)):
            try:
                self._mc.stopMove(*args)
                stop_move_ok = True
                any_stop_ok = True
                break
            except Exception as exc:
                self.get_logger().warning(f"stopMove{args} failed: {exc}")
        if not stop_move_ok:
            self.get_logger().warning("stopMove failed for all argument variants")

        stop_line_ok = False
        for args in ((1.0, 1.0), (0.5, 0.5), (0.1, 0.1)):
            try:
                self._mc.stopLine(*args)
                stop_line_ok = True
                any_stop_ok = True
                break
            except Exception as exc:
                self.get_logger().warning(f"stopLine{args} failed: {exc}")
        if not stop_line_ok:
            self.get_logger().warning("stopLine failed for all argument variants")

        stop_joint_ok = False
        for args in ((1.0,), (0.5,), (0.1,)):
            try:
                self._mc.stopJoint(*args)
                stop_joint_ok = True
                any_stop_ok = True
                break
            except Exception as exc:
                self.get_logger().warning(f"stopJoint{args} failed: {exc}")
        if not stop_joint_ok:
            self.get_logger().warning("stopJoint failed for all argument variants")

        try:
            self._mc.clearPath()
            any_stop_ok = True
        except Exception as exc:
            self.get_logger().warning(f"clearPath failed: {exc}")

        if any_stop_ok:
            self._last_stop_time = time.monotonic()

        self.get_logger().info(f"safe stop motion done{msg_reason}")

    def handle_move_above(
        self,
        request: MoveAbove.Request,
        response: MoveAbove.Response,
    ) -> MoveAbove.Response:
        approach = float(request.approach_height)
        if approach <= 0.0:
            approach = self.default_approach_height

        target_x = float(request.target.x)
        target_y = float(request.target.y)
        target_z = float(request.target.z)

        target_tcp_pose = [
            target_x,
            target_y,
            target_z + approach,
            self.default_rx,
            self.default_ry,
            self.default_rz,
        ]
        return self._execute_tcp_pose_action(target_tcp_pose, "move_above", response)

    def handle_move_tcp_pose(
        self,
        request: MoveTcpPose.Request,
        response: MoveTcpPose.Response,
    ) -> MoveTcpPose.Response:
        tcp_pose = [
            float(request.x),
            float(request.y),
            float(request.z),
            float(request.rx),
            float(request.ry),
            float(request.rz),
        ]
        return self._execute_tcp_pose_action(tcp_pose, "move_tcp_pose", response)

    def _execute_tcp_pose_action(
        self, tcp_pose: Sequence[float], action_name: str, response: Any
    ) -> Any:
        final_x = float(tcp_pose[0])
        final_y = float(tcp_pose[1])
        final_z = float(tcp_pose[2])
        pose_text = format_tcp_pose(tcp_pose)

        ok, reason = self._workspace_ok(final_x, final_y, final_z)
        if not ok:
            response.success = False
            response.message = (
                "workspace out of range: "
                f"{reason}; "
                f"workspace x=[{self.workspace_x_min:.6f},{self.workspace_x_max:.6f}], "
                f"y=[{self.workspace_y_min:.6f},{self.workspace_y_max:.6f}], "
                f"z=[{self.workspace_z_min:.6f},{self.workspace_z_max:.6f}]"
            )
            self.get_logger().warning(
                f"reject {action_name} (TCP pose): {pose_text}; {reason}"
            )
            return response

        self.get_logger().info(f"{action_name} request accepted (TCP pose): {pose_text}")

        if self.dry_run:
            response.success = True
            response.message = f"dry_run accepted: tcp_pose={pose_text}"
            return response

        self._wait_post_stop_settle_if_needed()

        if self.skip_near_target:
            current_tcp_pose = self._get_current_tcp_pose()
            if current_tcp_pose is None:
                self.get_logger().warning(
                    f"{action_name}: current tcp pose unavailable, continue moveLine (target={pose_text})"
                )
            else:
                position_delta, rotation_delta = self._compute_pose_deltas(
                    current_tcp_pose, tcp_pose
                )
                current_pose_text = format_tcp_pose(current_tcp_pose)
                self.get_logger().info(
                    f"{action_name}: current_tcp_pose={current_pose_text}, "
                    f"target_tcp_pose={pose_text}, "
                    f"position_delta={position_delta:.6f}m, "
                    f"rotation_delta={rotation_delta:.6f}rad"
                )
                if (
                    position_delta <= self.near_position_epsilon_m
                    and rotation_delta <= self.near_rotation_epsilon_rad
                ):
                    response.success = True
                    response.message = (
                        "target already reached, skip moveLine: "
                        f"position_delta={position_delta:.6f}m<=eps({self.near_position_epsilon_m:.6f}), "
                        f"rotation_delta={rotation_delta:.6f}rad<=eps({self.near_rotation_epsilon_rad:.6f}), "
                        f"current_tcp_pose={current_pose_text}, target_tcp_pose={pose_text}"
                    )
                    self.get_logger().info(
                        f"{action_name}: {response.message}"
                    )
                    return response

        ok_move, move_msg = self.execute_move_line(tcp_pose)
        if ok_move:
            response.success = True
            response.message = f"{action_name} done: tcp_pose={pose_text}"
        else:
            response.success = False
            response.message = f"{action_name} failed: {move_msg}; tcp_pose={pose_text}"
            self.get_logger().error(response.message)
        return response

    def handle_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        _ = request
        if self.dry_run:
            response.success = True
            response.message = "dry_run: no motion to stop"
            return response
        self.safe_stop_motion("service /arm/stop")
        response.success = True
        response.message = "stop command sent"
        return response

    def destroy_node(self) -> bool:
        if not self.dry_run:
            self.safe_stop_motion("node destroy")
        self.disconnect_robot()
        return super().destroy_node()


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node: AuboArmExecutorNode | None = None
    executor: MultiThreadedExecutor | None = None
    exit_code = 0
    try:
        node = AuboArmExecutorNode()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning(
                "KeyboardInterrupt received, sending safe stop before shutdown"
            )
            node.safe_stop_motion("KeyboardInterrupt")
    except Exception as exc:
        exit_code = 1
        if node is not None:
            node.get_logger().error(f"node fatal error: {exc}")
        else:
            print(f"[aubo_arm_executor_node] fatal error: {exc}", flush=True)
    finally:
        if node is not None:
            try:
                node.safe_stop_motion("main finally before executor shutdown")
            except Exception as exc:
                node.get_logger().error(
                    f"safe_stop before executor shutdown failed: {exc}"
                )

        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except TypeError:
                executor.shutdown()
            except KeyboardInterrupt:
                pass
            except Exception as exc:
                if node is not None:
                    node.get_logger().warning(f"executor shutdown exception: {exc}")

        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
