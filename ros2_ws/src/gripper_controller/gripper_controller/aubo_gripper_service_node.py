from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rclpy
import yaml
from rclpy.node import Node
from sorting_interfaces.srv import SetGripper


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


@dataclass(frozen=True)
class AuboSdkConfig:
    model: str
    ip: str
    port: int
    username: str
    password: str
    wait_timeout_sec: float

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
        return cls(
            model=str(robot_cfg.get("model", "aubo_i10H")),
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=int(port_value),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
            wait_timeout_sec=float(motion_cfg.get("wait_timeout_sec", 45.0)),
        )


@dataclass(frozen=True)
class GripperConfig:
    backend: str
    io_domain: str
    active_high: bool
    open_pin: int
    close_pin: int
    lock_pin: int
    release_pin: int
    control_mode: str
    auto_off_sec: float
    startup_force_all_off: bool
    shutdown_force_all_off: bool
    failure_force_all_off: bool
    shutdown_force_all_off_retry_count: int
    shutdown_force_all_off_retry_interval_sec: float
    shutdown_settle_sec: float
    verify_outputs_after_shutdown: bool

    @classmethod
    def load(cls, config_path: str | Path) -> "GripperConfig":
        path = Path(config_path).resolve()
        with path.open("r", encoding="utf-8") as f:
            payload = yaml.safe_load(f)

        if not isinstance(payload, dict):
            raise RuntimeError("gripper 配置文件必须是 YAML 对象")
        raw = payload.get("gripper", {})
        if not isinstance(raw, dict):
            raise RuntimeError("gripper 配置文件缺少 gripper 节点")

        io_domain = str(raw.get("io_domain", "standard")).strip().lower()
        if io_domain not in {"standard", "configurable", "tool"}:
            raise RuntimeError("gripper.io_domain 必须是 standard/configurable/tool")

        control_mode = str(raw.get("control_mode", "hold")).strip().lower()
        if control_mode not in {"hold", "pulse"}:
            raise RuntimeError("gripper.control_mode 必须是 hold 或 pulse")

        cfg = cls(
            backend=str(raw.get("backend", "aubo_sdk_io")),
            io_domain=io_domain,
            active_high=_parse_bool(raw.get("active_high", True), default=True),
            open_pin=int(raw.get("open_pin", 4)),
            close_pin=int(raw.get("close_pin", 5)),
            lock_pin=int(raw.get("lock_pin", 3)),
            release_pin=int(raw.get("release_pin", 2)),
            control_mode=control_mode,
            auto_off_sec=float(raw.get("auto_off_sec", 0.0)),
            startup_force_all_off=_parse_bool(raw.get("startup_force_all_off", True), default=True),
            shutdown_force_all_off=_parse_bool(raw.get("shutdown_force_all_off", True), default=True),
            failure_force_all_off=_parse_bool(raw.get("failure_force_all_off", True), default=True),
            shutdown_force_all_off_retry_count=int(
                raw.get("shutdown_force_all_off_retry_count", 3)
            ),
            shutdown_force_all_off_retry_interval_sec=float(
                raw.get("shutdown_force_all_off_retry_interval_sec", 0.15)
            ),
            shutdown_settle_sec=float(raw.get("shutdown_settle_sec", 0.5)),
            verify_outputs_after_shutdown=_parse_bool(
                raw.get("verify_outputs_after_shutdown", True), default=True
            ),
        )

        if cfg.open_pin == cfg.close_pin:
            raise RuntimeError("gripper.open_pin 与 gripper.close_pin 不能相同")
        if cfg.auto_off_sec < 0.0:
            raise RuntimeError("gripper.auto_off_sec 不能小于 0")
        if cfg.shutdown_force_all_off_retry_count < 1:
            raise RuntimeError("gripper.shutdown_force_all_off_retry_count 必须 >= 1")
        if cfg.shutdown_force_all_off_retry_interval_sec < 0.0:
            raise RuntimeError(
                "gripper.shutdown_force_all_off_retry_interval_sec 不能小于 0"
            )
        if cfg.shutdown_settle_sec < 0.0:
            raise RuntimeError("gripper.shutdown_settle_sec 不能小于 0")
        return cfg


class AuboGripperServiceNode(Node):
    def __init__(self) -> None:
        super().__init__("aubo_gripper_service_node")

        self.declare_parameter("aubo_config_path", "aubo/control/aubo_config.json")
        self.declare_parameter("gripper_config_path", "gripper_controller/config/gripper_config.yaml")

        self.aubo_config_path = resolve_repo_path(
            str(self.get_parameter("aubo_config_path").value)
        )
        self.gripper_config_path = resolve_repo_path(
            str(self.get_parameter("gripper_config_path").value)
        )

        self.aubo_cfg = AuboSdkConfig.load(self.aubo_config_path)
        self.gripper_cfg = GripperConfig.load(self.gripper_config_path)

        self._sdk = None
        self._rpc_client = None
        self._io_control = None
        self._connected = False
        self._logined = False

        self.get_logger().info(
            "gripper config: "
            f"backend={self.gripper_cfg.backend}, domain={self.gripper_cfg.io_domain}, "
            f"open_pin={self.gripper_cfg.open_pin}, close_pin={self.gripper_cfg.close_pin}, "
            f"lock_pin={self.gripper_cfg.lock_pin}, release_pin={self.gripper_cfg.release_pin}, "
            f"control_mode={self.gripper_cfg.control_mode}, auto_off_sec={self.gripper_cfg.auto_off_sec}, "
            f"shutdown_retry={self.gripper_cfg.shutdown_force_all_off_retry_count}, "
            f"shutdown_retry_interval={self.gripper_cfg.shutdown_force_all_off_retry_interval_sec}, "
            f"shutdown_settle={self.gripper_cfg.shutdown_settle_sec}, "
            f"verify_outputs_after_shutdown={self.gripper_cfg.verify_outputs_after_shutdown}"
        )

        try:
            self.connect_robot()
            if self.gripper_cfg.startup_force_all_off:
                self.force_all_off()

            self._service = self.create_service(
                SetGripper,
                "/gripper/set_state",
                self.handle_set_state,
            )
            self.get_logger().info("service ready: /gripper/set_state")
        except Exception:
            self.disconnect_robot()
            raise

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
        sdk = self._import_sdk()
        self._rpc_client = sdk.RpcClient()

        timeout_ms = int(max(1000, (self.aubo_cfg.wait_timeout_sec + 2.0) * 1000))
        try:
            self._rpc_client.setRequestTimeout(timeout_ms)
        except Exception:
            pass

        self._rpc_client.connect(self.aubo_cfg.ip, self.aubo_cfg.port)
        if not self._rpc_client.hasConnected():
            raise RuntimeError(f"连接失败: {self.aubo_cfg.ip}:{self.aubo_cfg.port}")
        self._connected = True

        self._rpc_client.login(self.aubo_cfg.username, self.aubo_cfg.password)
        if not self._rpc_client.hasLogined():
            raise RuntimeError("登录失败，请检查用户名和密码")
        self._logined = True

        robot_names = self._rpc_client.getRobotNames()
        if not robot_names:
            raise RuntimeError("登录成功但未获取到机器人名称")

        robot_interface = self._rpc_client.getRobotInterface(str(robot_names[0]))
        self._io_control = robot_interface.getIoControl()
        if self._io_control is None:
            raise RuntimeError("无法获取 IoControl 接口")

        self.get_logger().info(f"robot connected: {robot_names[0]}")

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
        self._io_control = None
        self._rpc_client = None

    def safe_shutdown_gripper(self, reason: str = "") -> None:
        msg_reason = f", reason={reason}" if reason else ""
        self.get_logger().warning(f"try safe shutdown gripper{msg_reason}")

        if self._rpc_client is None and not self._connected and not self._logined:
            self.get_logger().info(f"safe shutdown gripper skipped(no active sdk){msg_reason}")
            return

        try:
            self.force_all_off_retry(reason=reason)
        except Exception as exc:
            self.get_logger().warning(f"safe shutdown force_all_off_retry failed{msg_reason}: {exc}")

        if self.gripper_cfg.verify_outputs_after_shutdown:
            try:
                self.verify_outputs_off()
            except Exception as exc:
                self.get_logger().warning(
                    f"safe shutdown verify_outputs_off failed{msg_reason}: {exc}"
                )

        if self.gripper_cfg.shutdown_settle_sec > 0.0:
            try:
                time.sleep(self.gripper_cfg.shutdown_settle_sec)
            except Exception:
                pass

        try:
            self.disconnect_robot()
        except Exception as exc:
            self.get_logger().warning(f"safe shutdown disconnect failed{msg_reason}: {exc}")

        self.get_logger().info(f"safe shutdown gripper done{msg_reason}")

    def _get_output_setter(self):
        if self._io_control is None:
            raise RuntimeError("IoControl 未初始化")
        mapping = {
            "standard": "setStandardDigitalOutput",
            "configurable": "setConfigurableDigitalOutput",
            "tool": "setToolDigitalOutput",
        }
        method_name = mapping[self.gripper_cfg.io_domain]
        method = getattr(self._io_control, method_name, None)
        if not callable(method):
            raise RuntimeError(f"IoControl 不支持方法: {method_name}")
        return method, method_name

    def _get_output_getter(self):
        if self._io_control is None:
            return None, ""
        mapping = {
            "standard": "getStandardDigitalOutput",
            "configurable": "getConfigurableDigitalOutput",
            "tool": "getToolDigitalOutput",
        }
        method_name = mapping[self.gripper_cfg.io_domain]
        method = getattr(self._io_control, method_name, None)
        if not callable(method):
            self.get_logger().warning(f"IoControl 不支持方法: {method_name}")
            return None, method_name
        return method, method_name

    def _normalize_output_level(self, value: Any) -> bool | None:
        if isinstance(value, bool):
            return bool(value)
        if isinstance(value, (int, float)):
            return bool(int(value))
        if isinstance(value, (list, tuple)):
            if len(value) == 0:
                return None
            if len(value) == 2 and isinstance(value[0], int):
                ret_code = int(value[0])
                if ret_code != 0:
                    return None
                return self._normalize_output_level(value[1])
            return self._normalize_output_level(value[-1])
        return None

    def get_output(self, pin: int) -> bool | None:
        getter, method_name = self._get_output_getter()
        if getter is None:
            return None
        try:
            raw_value = getter(int(pin))
        except Exception as exc:
            self.get_logger().warning(f"{method_name}(pin={pin}) failed: {exc}")
            return None

        raw_level = self._normalize_output_level(raw_value)
        if raw_level is None:
            self.get_logger().warning(
                f"{method_name}(pin={pin}) returned unreadable value: {raw_value}"
            )
            return None

        logical_enabled = raw_level if self.gripper_cfg.active_high else (not raw_level)
        return bool(logical_enabled)

    def set_output(self, pin: int, enabled: bool) -> None:
        setter, method_name = self._get_output_setter()
        level = bool(enabled if self.gripper_cfg.active_high else (not enabled))
        ret = setter(int(pin), level)
        if isinstance(ret, bool) and not ret:
            raise RuntimeError(f"{method_name}(pin={pin}, level={level}) returned False")
        if isinstance(ret, int) and ret != 0:
            raise RuntimeError(f"{method_name}(pin={pin}, level={level}) returned {ret}")

    def force_all_off(self) -> None:
        self.set_output(self.gripper_cfg.open_pin, False)
        self.set_output(self.gripper_cfg.close_pin, False)
        self.set_output(self.gripper_cfg.lock_pin, False)
        self.set_output(self.gripper_cfg.release_pin, False)
        self.get_logger().info("gripper action: off")

    def force_all_off_retry(self, reason: str = "") -> None:
        msg_reason = f", reason={reason}" if reason else ""
        retry_count = self.gripper_cfg.shutdown_force_all_off_retry_count
        retry_interval = self.gripper_cfg.shutdown_force_all_off_retry_interval_sec
        success_count = 0

        for i in range(retry_count):
            attempt = i + 1
            self.get_logger().info(
                f"force_all_off retry attempt {attempt}/{retry_count}{msg_reason}"
            )
            try:
                self.force_all_off()
                success_count += 1
            except Exception as exc:
                self.get_logger().warning(
                    f"force_all_off failed at attempt {attempt}/{retry_count}{msg_reason}: {exc}"
                )
            if attempt < retry_count and retry_interval > 0.0:
                time.sleep(retry_interval)

        if success_count == 0:
            self.get_logger().warning(
                f"force_all_off retry exhausted with no success{msg_reason}"
            )

    def verify_outputs_off(self) -> None:
        pins = [
            ("open_pin", self.gripper_cfg.open_pin),
            ("close_pin", self.gripper_cfg.close_pin),
            ("lock_pin", self.gripper_cfg.lock_pin),
            ("release_pin", self.gripper_cfg.release_pin),
        ]

        def read_all(tag: str) -> tuple[bool, bool]:
            all_readable = True
            any_enabled = False
            for pin_name, pin in pins:
                logical_enabled = self.get_output(pin)
                if logical_enabled is None:
                    all_readable = False
                    self.get_logger().warning(
                        f"{tag} verify pin={pin_name}({pin}) logical_enabled=unknown"
                    )
                else:
                    if logical_enabled:
                        any_enabled = True
                    self.get_logger().info(
                        f"{tag} verify pin={pin_name}({pin}) logical_enabled={logical_enabled}"
                    )
            return all_readable, any_enabled

        all_readable, any_enabled = read_all("shutdown")
        if not all_readable:
            self.get_logger().warning(
                "verify_outputs_off skipped strict check because getter is unavailable"
            )
            return

        if not any_enabled:
            return

        self.get_logger().warning(
            "verify_outputs_off found logical_enabled=True, retry force_all_off"
        )
        self.force_all_off_retry(reason="verify_outputs_off")
        _, any_enabled_final = read_all("shutdown final")
        if any_enabled_final:
            self.get_logger().warning("verify_outputs_off final check still has enabled outputs")
        else:
            self.get_logger().info("verify_outputs_off final check all outputs are off")

    def _maybe_auto_off(self, pin: int) -> None:
        if self.gripper_cfg.auto_off_sec <= 0.0:
            return
        time.sleep(self.gripper_cfg.auto_off_sec)
        self.set_output(pin, False)
        self.get_logger().info(
            f"gripper auto_off: pin={pin} after {self.gripper_cfg.auto_off_sec:.3f}s"
        )

    def open_gripper(self) -> None:
        self.set_output(self.gripper_cfg.close_pin, False)
        self.set_output(self.gripper_cfg.open_pin, True)
        self.set_output(self.gripper_cfg.lock_pin, False)
        self.set_output(self.gripper_cfg.release_pin, False)
        self.get_logger().info("gripper action: open")
        self._maybe_auto_off(self.gripper_cfg.open_pin)

    def close_gripper(self) -> None:
        self.set_output(self.gripper_cfg.open_pin, False)
        self.set_output(self.gripper_cfg.close_pin, True)
        self.set_output(self.gripper_cfg.lock_pin, False)
        self.set_output(self.gripper_cfg.release_pin, False)
        self.get_logger().info("gripper action: close")
        self._maybe_auto_off(self.gripper_cfg.close_pin)

    def handle_set_state(self, request: SetGripper.Request, response: SetGripper.Response):
        command = str(request.command).strip().lower()
        try:
            if command == "open":
                self.open_gripper()
                response.success = True
                response.message = "open done"
                return response
            if command == "close":
                self.close_gripper()
                response.success = True
                response.message = "close done"
                return response
            if command == "off":
                self.force_all_off()
                response.success = True
                response.message = "off done"
                return response

            response.success = False
            response.message = f"unsupported command: {command} (expected: open/close/off)"
            return response
        except Exception as exc:
            self.get_logger().error(f"gripper command failed: command={command}, error={exc}")
            if self.gripper_cfg.failure_force_all_off:
                try:
                    self.force_all_off()
                except Exception as off_exc:
                    self.get_logger().error(f"failure_force_all_off failed: {off_exc}")
            response.success = False
            response.message = f"command {command} failed: {exc}"
            return response

    def destroy_node(self) -> bool:
        try:
            self.safe_shutdown_gripper("node destroy")
        except Exception as exc:
            self.get_logger().warning(f"safe shutdown in destroy_node failed: {exc}")
        return super().destroy_node()


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node: AuboGripperServiceNode | None = None
    exit_code = 0
    try:
        node = AuboGripperServiceNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.safe_shutdown_gripper("KeyboardInterrupt")
    except Exception as exc:
        exit_code = 1
        if node is not None:
            node.get_logger().error(f"node fatal error: {exc}")
        else:
            print(f"[aubo_gripper_service_node] fatal error: {exc}", flush=True)
    finally:
        if node is not None:
            try:
                node.safe_shutdown_gripper("main finally")
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
