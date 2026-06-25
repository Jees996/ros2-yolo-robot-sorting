"""Gripper backends for SDK-based IO control."""

from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol


GRIPPER_ACTIONS = ("open", "close", "lock", "release")
IO_DOMAIN_STANDARD = "standard"
IO_DOMAIN_TOOL = "tool"
BACKEND_AUBO_SDK_IO = "aubo_sdk_io"
BACKEND_DRY_RUN = "dry_run"
CONTROL_MODE_PULSE = "pulse"
CONTROL_MODE_HOLD = "hold"

DEFAULT_ACTION_PINS = {
    "open": 4,
    "close": 5,
    "lock": 3,
    "release": 2,
}
COMMAND_STATE_BY_ACTION = {
    "open": "open",
    "close": "closed",
    "lock": "locked",
    "release": "released",
    "all_off": "all_off",
}


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _parse_bool(value: Any, default: bool) -> bool:
    if value is None:
        return default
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
    raise ValueError(f"invalid bool value: {value!r}")


@dataclass(frozen=True)
class RobotConnectionConfig:
    ip: str
    port: int
    username: str
    password: str


@dataclass(frozen=True)
class GripperActionConfig:
    pin: int
    pulse_sec: float
    action_delay_sec: float


@dataclass(frozen=True)
class GripperConfig:
    enabled: bool
    backend: str
    io_domain: str
    control_mode: str
    active_high: bool
    default_pulse_sec: float
    default_action_delay_sec: float
    place_open_to_off_delay_sec: float
    startup_force_all_off: bool
    failure_force_all_off: bool
    actions: dict[str, GripperActionConfig]
    robot: RobotConnectionConfig

    @classmethod
    def load(cls, config_path: str | Path) -> "GripperConfig":
        path = Path(config_path).resolve()
        config_dict = _load_json(path)
        robot_cfg = (
            config_dict.get("robot", {})
            if isinstance(config_dict.get("robot"), dict)
            else {}
        )
        gripper_cfg = (
            config_dict.get("gripper", {})
            if isinstance(config_dict.get("gripper"), dict)
            else {}
        )
        robot = RobotConnectionConfig(
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=int(robot_cfg.get("rpc_port", robot_cfg.get("port", 30004))),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
        )

        enabled = _parse_bool(gripper_cfg.get("enabled", False), False)
        backend = str(gripper_cfg.get("backend", BACKEND_AUBO_SDK_IO)).strip().lower()
        if backend not in {BACKEND_AUBO_SDK_IO, BACKEND_DRY_RUN}:
            raise ValueError(
                f"gripper.backend must be one of "
                f"{BACKEND_AUBO_SDK_IO!r}/{BACKEND_DRY_RUN!r}"
            )

        io_domain = str(gripper_cfg.get("io_domain", IO_DOMAIN_STANDARD)).strip().lower()
        if io_domain not in {IO_DOMAIN_STANDARD, IO_DOMAIN_TOOL}:
            raise ValueError("gripper.io_domain must be 'standard' or 'tool'")

        control_mode = str(
            gripper_cfg.get("control_mode", CONTROL_MODE_PULSE)
        ).strip().lower()
        if control_mode not in {CONTROL_MODE_PULSE, CONTROL_MODE_HOLD}:
            raise ValueError("gripper.control_mode must be 'pulse' or 'hold'")

        active_high = _parse_bool(gripper_cfg.get("active_high", True), True)
        default_pulse_sec = float(gripper_cfg.get("default_pulse_sec", 0.2))
        default_action_delay_sec = float(gripper_cfg.get("default_action_delay_sec", 0.3))
        place_open_to_off_delay_sec = float(
            gripper_cfg.get("place_open_to_off_delay_sec", 0.0)
        )
        startup_force_all_off = _parse_bool(
            gripper_cfg.get("startup_force_all_off", True),
            True,
        )
        failure_force_all_off = _parse_bool(
            gripper_cfg.get("failure_force_all_off", True),
            True,
        )
        if control_mode == CONTROL_MODE_PULSE and default_pulse_sec <= 0.0:
            raise ValueError("gripper.default_pulse_sec must be > 0")
        if default_action_delay_sec < 0.0:
            raise ValueError("gripper.default_action_delay_sec must be >= 0")
        if place_open_to_off_delay_sec < 0.0:
            raise ValueError("gripper.place_open_to_off_delay_sec must be >= 0")

        raw_actions = (
            gripper_cfg.get("actions", {})
            if isinstance(gripper_cfg.get("actions"), dict)
            else {}
        )
        actions: dict[str, GripperActionConfig] = {}
        for action in GRIPPER_ACTIONS:
            action_cfg = raw_actions.get(action, {})
            if action_cfg is None:
                action_cfg = {}
            if not isinstance(action_cfg, dict):
                raise ValueError(f"gripper.actions.{action} must be an object")
            pin = int(action_cfg.get("pin", DEFAULT_ACTION_PINS[action]))
            pulse_sec = float(action_cfg.get("pulse_sec", default_pulse_sec))
            action_delay_sec = float(
                action_cfg.get("action_delay_sec", default_action_delay_sec)
            )
            if pin < 0:
                raise ValueError(f"gripper.actions.{action}.pin must be >= 0")
            if control_mode == CONTROL_MODE_PULSE and pulse_sec <= 0.0:
                raise ValueError(f"gripper.actions.{action}.pulse_sec must be > 0")
            if action_delay_sec < 0.0:
                raise ValueError(f"gripper.actions.{action}.action_delay_sec must be >= 0")
            actions[action] = GripperActionConfig(
                pin=pin,
                pulse_sec=pulse_sec,
                action_delay_sec=action_delay_sec,
            )

        return cls(
            enabled=enabled,
            backend=backend,
            io_domain=io_domain,
            control_mode=control_mode,
            active_high=active_high,
            default_pulse_sec=default_pulse_sec,
            default_action_delay_sec=default_action_delay_sec,
            place_open_to_off_delay_sec=place_open_to_off_delay_sec,
            startup_force_all_off=startup_force_all_off,
            failure_force_all_off=failure_force_all_off,
            actions=actions,
            robot=robot,
        )


@dataclass(frozen=True)
class GripperActionResult:
    action: str
    ok: bool
    elapsed_sec: float
    pin: int | None
    pulse_sec: float | None
    action_delay_sec: float | None
    io_domain: str
    error: str | None = None

    def to_debug_dict(self) -> dict[str, Any]:
        return {
            "action": self.action,
            "ok": self.ok,
            "elapsed_sec": self.elapsed_sec,
            "pin": self.pin,
            "pulse_sec": self.pulse_sec,
            "action_delay_sec": self.action_delay_sec,
            "io_domain": self.io_domain,
            "error": self.error,
        }


class GripperBackend(Protocol):
    enabled: bool
    backend_name: str

    def ensure_ready(self) -> None:
        ...

    def execute(self, action: str) -> GripperActionResult:
        ...

    def get_state(self) -> dict[str, Any]:
        ...

    def shutdown(self) -> None:
        ...


class DryRunGripperBackend:
    def __init__(self, config: GripperConfig) -> None:
        self.config = config
        self.enabled = config.enabled
        self.backend_name = BACKEND_DRY_RUN
        self.history: list[dict[str, Any]] = []
        self._last_result: GripperActionResult | None = None
        self._commanded_state = "unknown"

    def ensure_ready(self) -> None:
        return None

    def execute(self, action: str) -> GripperActionResult:
        started = time.monotonic()
        if not self.enabled:
            result = GripperActionResult(
                action=action,
                ok=False,
                elapsed_sec=0.0,
                pin=None,
                pulse_sec=None,
                action_delay_sec=None,
                io_domain=self.config.io_domain,
                error="gripper is disabled",
            )
            self._last_result = result
            return result
        is_all_off = action == "all_off"
        action_cfg = self.config.actions.get(action)
        if action_cfg is None and not is_all_off:
            result = GripperActionResult(
                action=action,
                ok=False,
                elapsed_sec=0.0,
                pin=None,
                pulse_sec=None,
                action_delay_sec=None,
                io_domain=self.config.io_domain,
                error=f"unsupported action: {action}",
            )
            self._last_result = result
            return result

        action_pin = None if action_cfg is None else int(action_cfg.pin)
        action_pulse_sec = None if action_cfg is None else float(action_cfg.pulse_sec)
        action_delay_sec = (
            0.0
            if is_all_off
            else (
                self.config.default_action_delay_sec
                if action_cfg is None
                else float(action_cfg.action_delay_sec)
            )
        )
        if self.config.control_mode == CONTROL_MODE_PULSE and action_pulse_sec:
            time.sleep(action_pulse_sec)
        if action_delay_sec > 0.0:
            time.sleep(action_delay_sec)
        elapsed = time.monotonic() - started
        result = GripperActionResult(
            action=action,
            ok=True,
            elapsed_sec=elapsed,
            pin=action_pin,
            pulse_sec=action_pulse_sec,
            action_delay_sec=action_delay_sec,
            io_domain=self.config.io_domain,
        )
        event = result.to_debug_dict()
        event["backend"] = self.backend_name
        self.history.append(event)
        self._last_result = result
        self._commanded_state = COMMAND_STATE_BY_ACTION.get(action, self._commanded_state)
        return result

    def get_state(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "backend": self.backend_name,
            "commanded_state": self._commanded_state,
            "control_mode": self.config.control_mode,
            "place_open_to_off_delay_sec": self.config.place_open_to_off_delay_sec,
            "startup_force_all_off": self.config.startup_force_all_off,
            "failure_force_all_off": self.config.failure_force_all_off,
            "history_size": len(self.history),
            "last_result": (
                None if self._last_result is None else self._last_result.to_debug_dict()
            ),
        }

    def shutdown(self) -> None:
        return None


class AuboSdkIoGripperBackend:
    def __init__(self, config: GripperConfig) -> None:
        self.config = config
        self.enabled = config.enabled
        self.backend_name = BACKEND_AUBO_SDK_IO
        self._sdk = None
        self._rpc_client = None
        self._io = None
        self._connected = False
        self._logined = False
        self._last_result: GripperActionResult | None = None
        self._commanded_state = "unknown"
        self._lock = threading.Lock()

    def _import_sdk(self):
        if self._sdk is None:
            try:
                import pyaubo_sdk  # type: ignore[import-not-found]
            except ImportError as exc:  # pragma: no cover
                raise RuntimeError(
                    "pyaubo_sdk is unavailable; cannot use gripper SDK backend"
                ) from exc
            self._sdk = pyaubo_sdk
        return self._sdk

    def ensure_ready(self) -> None:
        if not self.enabled:
            return
        if self._logined and self._io is not None:
            return
        sdk = self._import_sdk()
        self._rpc_client = sdk.RpcClient()
        self._rpc_client.connect(self.config.robot.ip, self.config.robot.port)
        if not self._rpc_client.hasConnected():
            raise RuntimeError(
                f"gripper RPC connect failed: "
                f"{self.config.robot.ip}:{self.config.robot.port}"
            )
        self._connected = True

        self._rpc_client.login(self.config.robot.username, self.config.robot.password)
        if not self._rpc_client.hasLogined():
            raise RuntimeError("gripper RPC login failed")
        self._logined = True

        robot_names = self._rpc_client.getRobotNames()
        if not robot_names:
            raise RuntimeError("gripper RPC no robot names returned")
        robot_name = str(robot_names[0])
        self._io = self._rpc_client.getRobotInterface(robot_name).getIoControl()

    def _set_output(self, pin: int, value: bool) -> None:
        if self._io is None:
            raise RuntimeError("gripper IO control is unavailable")
        if self.config.io_domain == IO_DOMAIN_STANDARD:
            self._io.setStandardDigitalOutput(int(pin), bool(value))
            return
        self._io.setToolDigitalOutput(int(pin), bool(value))

    def _set_all_inactive(self) -> None:
        inactive = not self.config.active_high
        unique_pins = sorted({cfg.pin for cfg in self.config.actions.values()})
        for pin in unique_pins:
            self._set_output(pin, inactive)

    def execute(self, action: str) -> GripperActionResult:
        started = time.monotonic()
        with self._lock:
            if not self.enabled:
                result = GripperActionResult(
                    action=action,
                    ok=False,
                    elapsed_sec=0.0,
                    pin=None,
                    pulse_sec=None,
                    action_delay_sec=None,
                    io_domain=self.config.io_domain,
                    error="gripper is disabled",
                )
                self._last_result = result
                return result

            is_all_off = action == "all_off"
            action_cfg = self.config.actions.get(action)
            if action_cfg is None and not is_all_off:
                result = GripperActionResult(
                    action=action,
                    ok=False,
                    elapsed_sec=0.0,
                    pin=None,
                    pulse_sec=None,
                    action_delay_sec=None,
                    io_domain=self.config.io_domain,
                    error=f"unsupported action: {action}",
                )
                self._last_result = result
                return result

            action_pin = None if action_cfg is None else int(action_cfg.pin)
            action_pulse_sec = (
                None if action_cfg is None else float(action_cfg.pulse_sec)
            )
            action_delay_sec = (
                0.0
                if is_all_off
                else (
                    self.config.default_action_delay_sec
                    if action_cfg is None
                    else float(action_cfg.action_delay_sec)
                )
            )
            try:
                self.ensure_ready()
                self._set_all_inactive()
                if not is_all_off and action_pin is not None:
                    self._set_output(action_pin, self.config.active_high)
                    if self.config.control_mode == CONTROL_MODE_PULSE:
                        pulse_sec = action_pulse_sec or self.config.default_pulse_sec
                        if pulse_sec > 0.0:
                            time.sleep(pulse_sec)
                        self._set_output(action_pin, not self.config.active_high)
                if action_delay_sec > 0.0:
                    time.sleep(action_delay_sec)
            except Exception as exc:
                result = GripperActionResult(
                    action=action,
                    ok=False,
                    elapsed_sec=time.monotonic() - started,
                    pin=action_pin,
                    pulse_sec=action_pulse_sec,
                    action_delay_sec=action_delay_sec,
                    io_domain=self.config.io_domain,
                    error=str(exc),
                )
                self._last_result = result
                return result

            result = GripperActionResult(
                action=action,
                ok=True,
                elapsed_sec=time.monotonic() - started,
                pin=action_pin,
                pulse_sec=action_pulse_sec,
                action_delay_sec=action_delay_sec,
                io_domain=self.config.io_domain,
            )
            self._last_result = result
            self._commanded_state = COMMAND_STATE_BY_ACTION.get(
                action,
                self._commanded_state,
            )
            return result

    def get_state(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "backend": self.backend_name,
            "commanded_state": self._commanded_state,
            "io_domain": self.config.io_domain,
            "control_mode": self.config.control_mode,
            "place_open_to_off_delay_sec": self.config.place_open_to_off_delay_sec,
            "startup_force_all_off": self.config.startup_force_all_off,
            "failure_force_all_off": self.config.failure_force_all_off,
            "last_result": (
                None if self._last_result is None else self._last_result.to_debug_dict()
            ),
        }

    def shutdown(self) -> None:
        with self._lock:
            if self._rpc_client is None:
                return
            try:
                if self.enabled and self._io is not None:
                    self._set_all_inactive()
                    self._commanded_state = "all_off"
            except Exception:
                pass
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
            self._connected = False
            self._logined = False
            self._rpc_client = None
            self._io = None


def build_gripper_backend(
    config_path: str | Path,
    *,
    force_dry_run: bool = False,
) -> GripperBackend:
    config = GripperConfig.load(config_path)
    if force_dry_run or config.backend == BACKEND_DRY_RUN:
        return DryRunGripperBackend(config)
    return AuboSdkIoGripperBackend(config)
