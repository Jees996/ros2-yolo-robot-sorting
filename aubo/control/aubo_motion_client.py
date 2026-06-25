#!/usr/bin/env python3
"""AUBO motion helper for small TCP jogging.

Design goals:
- Reuse existing JSON config structure (robot/paths/runtime) and extend with motion.
- Configure higher collision detection + low speed after login.
- Work in simulation: if motion execId never becomes active, do not hang.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

import pyaubo_sdk

TCP_OFFSET_MODE_PRESERVE = "preserve"
TCP_OFFSET_MODE_OVERRIDE = "override"


def normalize_robot_model(value: Any) -> str:
    raw = str(value).strip()
    normalized = raw.replace(" ", "_").lower()
    aliases = {
        "i10h": "aubo_i10H",
        "aubo_i10h": "aubo_i10H",
    }
    return aliases.get(normalized, raw or "aubo_i10H")


def get_robot_port(robot_cfg: dict[str, Any], default: int = 30004) -> int:
    port_value = robot_cfg.get("port", robot_cfg.get("rpc_port", default))
    return int(port_value)


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _as_pose6(value: Any) -> list[float] | None:
    if value is None:
        return None

    if isinstance(value, (list, tuple)) and len(value) >= 6:
        try:
            return [float(value[i]) for i in range(6)]
        except Exception:
            return None

    attrs = ["x", "y", "z", "rx", "ry", "rz"]
    if all(hasattr(value, attr) for attr in attrs):
        try:
            return [float(getattr(value, attr)) for attr in attrs]
        except Exception:
            return None

    if isinstance(value, Iterable):
        try:
            items = list(value)
            if len(items) >= 6:
                return [float(items[i]) for i in range(6)]
        except Exception:
            return None

    return None


def _parse_tcp_offset_mode(value: Any) -> str:
    normalized = str(value).strip().lower()
    if normalized in {"", TCP_OFFSET_MODE_PRESERVE}:
        return TCP_OFFSET_MODE_PRESERVE
    if normalized == TCP_OFFSET_MODE_OVERRIDE:
        return TCP_OFFSET_MODE_OVERRIDE
    raise ValueError("motion.tcp_offset_mode must be 'preserve' or 'override'")


def _pose6_is_zero(pose6: Sequence[float] | None, tolerance: float = 1e-9) -> bool:
    if pose6 is None:
        return False
    return all(abs(float(value)) <= tolerance for value in pose6[:6])


def _pose6_close(
    lhs: Sequence[float] | None,
    rhs: Sequence[float] | None,
    tolerance: float = 1e-6,
) -> bool:
    if lhs is None or rhs is None:
        return False
    return all(
        abs(float(left) - float(right)) <= tolerance
        for left, right in zip(lhs[:6], rhs[:6])
    )


@dataclass(frozen=True)
class MotionConfig:
    collision_level: int = 6
    collision_stop_type: int = 1
    speed_fraction: float = 0.2
    tcp_offset_mode: str = TCP_OFFSET_MODE_PRESERVE
    tcp_offset: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    step_mm: float = 5.0
    max_offset_mm: float = 30.0

    move_line_speed: float = 0.2
    move_line_acc: float = 0.1

    wait_timeout_sec: float = 45.0
    dry_run: bool = False

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "MotionConfig":
        tcp_offset_raw = d.get("tcp_offset", [0, 0, 0, 0, 0, 0])
        tcp_offset: tuple[float, float, float, float, float, float]
        if isinstance(tcp_offset_raw, (list, tuple)) and len(tcp_offset_raw) == 6:
            try:
                tcp_offset = tuple(float(x) for x in tcp_offset_raw)  # type: ignore[assignment]
            except Exception:
                tcp_offset = cls.tcp_offset
        else:
            tcp_offset = cls.tcp_offset

        return cls(
            collision_level=int(d.get("collision_level", cls.collision_level)),
            collision_stop_type=int(d.get("collision_stop_type", cls.collision_stop_type)),
            speed_fraction=float(d.get("speed_fraction", cls.speed_fraction)),
            tcp_offset_mode=_parse_tcp_offset_mode(
                d.get("tcp_offset_mode", cls.tcp_offset_mode)
            ),
            tcp_offset=tcp_offset,
            step_mm=float(d.get("step_mm", cls.step_mm)),
            max_offset_mm=float(d.get("max_offset_mm", cls.max_offset_mm)),
            move_line_speed=float(d.get("move_line_speed", cls.move_line_speed)),
            move_line_acc=float(d.get("move_line_acc", cls.move_line_acc)),
            wait_timeout_sec=float(d.get("wait_timeout_sec", cls.wait_timeout_sec)),
            dry_run=bool(d.get("dry_run", cls.dry_run)),
        )


@dataclass(frozen=True)
class AuboMotionClientConfig:
    model: str
    ip: str
    port: int
    rtde_port: int
    username: str
    password: str
    output_dir: Path
    log_level: str
    motion: MotionConfig

    @classmethod
    def from_dict(cls, config: dict[str, Any], base_dir: Path) -> "AuboMotionClientConfig":
        robot_cfg = config.get("robot", {}) if isinstance(config.get("robot"), dict) else {}
        paths_cfg = config.get("paths", {}) if isinstance(config.get("paths"), dict) else {}
        runtime_cfg = config.get("runtime", {}) if isinstance(config.get("runtime"), dict) else {}
        motion_cfg = config.get("motion", {}) if isinstance(config.get("motion"), dict) else {}

        output_dir = Path(paths_cfg.get("output_dir", "output"))
        if not output_dir.is_absolute():
            output_dir = base_dir / output_dir

        return cls(
            model=normalize_robot_model(robot_cfg.get("model", "aubo_i10H")),
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=get_robot_port(robot_cfg, 30004),
            rtde_port=int(robot_cfg.get("rtde_port", 30010)),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
            output_dir=output_dir,
            log_level=str(runtime_cfg.get("log_level", "INFO")),
            motion=MotionConfig.from_dict(motion_cfg),
        )

    @classmethod
    def load(cls, config_path: str | Path) -> "AuboMotionClientConfig":
        path = Path(config_path).resolve()
        config_dict = _load_json(path)
        return cls.from_dict(config_dict, path.parent)

    def to_ros_driver_parameters(self) -> dict[str, Any]:
        return {
            "aubo_type": self.model,
            "robot_ip": self.ip,
            "rpc_port": self.port,
            "rtde_port": self.rtde_port,
            "username": self.username,
            "password": self.password,
        }


@dataclass(frozen=True)
class MoveResult:
    ok: bool
    assumed: bool
    started: bool
    timed_out: bool
    elapsed_sec: float
    exec_id: int | None
    error: str | None = None


class AuboMotionClient:
    def __init__(self, config_path: str | Path) -> None:
        self.config_path = Path(config_path).resolve()
        self.config_dict = _load_json(self.config_path)
        self.config = AuboMotionClientConfig.from_dict(self.config_dict, self.config_path.parent)

        self.rpc_client = pyaubo_sdk.RpcClient()
        self.robot_name: str | None = None
        self.connected = False
        self.logined = False

        self._robot_interface = None
        self._mc = None
        self._rs = None
        self._rc = None
        self.controller_tcp_offset: list[float] | None = None
        self.tcp_offset_applied = False
        self.tcp_offset_warning: str | None = None

    @property
    def motion(self) -> MotionConfig:
        return self.config.motion

    def _read_controller_tcp_offset(self) -> list[float] | None:
        if self._rc is None:
            return None
        getter = getattr(self._rc, "getTcpOffset", None)
        if not callable(getter):
            return None
        try:
            return _as_pose6(getter())
        except Exception:
            return None

    def connect(self) -> bool:
        try:
            timeout_ms = int(max(1000, (self.motion.wait_timeout_sec + 2.0) * 1000))
            self.rpc_client.setRequestTimeout(timeout_ms)
        except Exception:
            pass

        self.rpc_client.connect(self.config.ip, self.config.port)
        if not self.rpc_client.hasConnected():
            print(f"连接失败: {self.config.ip}:{self.config.port}")
            return False
        self.connected = True
        print(f"连接成功: {self.config.ip}:{self.config.port}")
        return True

    def login(self) -> bool:
        if not self.connected:
            print("请先连接机械臂")
            return False

        self.rpc_client.login(self.config.username, self.config.password)
        if not self.rpc_client.hasLogined():
            print("登录失败，请检查用户名和密码")
            return False

        robot_names = self.rpc_client.getRobotNames()
        if not robot_names:
            print("登录成功但未获取到机器人名称")
            return False

        self.robot_name = str(robot_names[0])
        self.logined = True

        self._robot_interface = self.rpc_client.getRobotInterface(self.robot_name)
        self._mc = self._robot_interface.getMotionControl()
        self._rs = self._robot_interface.getRobotState()
        self._rc = self._robot_interface.getRobotConfig()

        print(f"登录成功: {self.robot_name}")
        return True

    def configure_motion(self) -> None:
        if not self.logined:
            raise RuntimeError("机械臂尚未登录")

        # Start runtime planner (as examples do). In simulation it may already be started.
        try:
            self.rpc_client.getRuntimeMachine().start()
            time.sleep(0.2)
        except Exception:
            pass

        m = self.motion
        assert self._mc is not None
        assert self._rc is not None

        try:
            self._rc.setCollisionLevel(int(m.collision_level))
        except Exception as exc:
            print(f"设置碰撞等级失败: {exc}")

        try:
            self._rc.setCollisionStopType(int(m.collision_stop_type))
        except Exception as exc:
            print(f"设置碰撞停止类型失败: {exc}")

        try:
            self._mc.setSpeedFraction(float(m.speed_fraction))
        except Exception as exc:
            print(f"设置速度比例失败: {exc}")

        self.controller_tcp_offset = self._read_controller_tcp_offset()
        self.tcp_offset_applied = False
        self.tcp_offset_warning = None

        if m.tcp_offset_mode == TCP_OFFSET_MODE_OVERRIDE:
            try:
                self._rc.setTcpOffset(list(m.tcp_offset))
            except Exception as exc:
                print(f"设置 TCP 偏移失败: {exc}")
                raise

            readback = self._read_controller_tcp_offset()
            self.controller_tcp_offset = readback
            self.tcp_offset_applied = True
            if not _pose6_close(readback, m.tcp_offset):
                raise RuntimeError(
                    "TCP 偏移写入后读回校验失败: "
                    f"target={list(m.tcp_offset)}, readback={readback}"
                )
        elif _pose6_is_zero(self.controller_tcp_offset):
            self.tcp_offset_warning = (
                "当前控制器 TCP 偏移为全零；程序保持 preserve 模式，不会自动覆盖。"
            )
            print(f"WARNING: {self.tcp_offset_warning}")

        print(
            "运动参数已配置: "
            f"collision_level={m.collision_level}, collision_stop_type={m.collision_stop_type}, "
            f"speed_fraction={m.speed_fraction}, move_line_speed={m.move_line_speed}, "
            f"move_line_acc={m.move_line_acc}, wait_timeout_sec={m.wait_timeout_sec}, dry_run={m.dry_run}, "
            f"tcp_offset_mode={m.tcp_offset_mode}, tcp_offset_applied={self.tcp_offset_applied}"
        )
        print(f"controller_tcp_offset: {self.controller_tcp_offset}")

    def disconnect(self) -> None:
        try:
            if self.logined:
                self.rpc_client.logout()
        except Exception:
            pass

        try:
            if self.connected:
                self.rpc_client.disconnect()
        except Exception:
            pass

        self.connected = False
        self.logined = False
        self.robot_name = None
        self._robot_interface = None
        self._mc = None
        self._rs = None
        self._rc = None
        self.controller_tcp_offset = None
        self.tcp_offset_applied = False
        self.tcp_offset_warning = None

    def get_tcp_pose(self) -> list[float] | None:
        if not self.logined or self._rs is None:
            return None
        try:
            return _as_pose6(self._rs.getTcpPose())
        except Exception:
            return None

    def is_collision_occurred(self) -> bool | None:
        if not self.logined or self._rs is None:
            return None
        fn = getattr(self._rs, "isCollisionOccurred", None)
        if callable(fn):
            try:
                return bool(fn())
            except Exception:
                return None
        return None

    def _wait_arrival_sim_safe(self, timeout_sec: float) -> MoveResult:
        assert self._mc is not None

        poll_sec = 0.05
        t0 = time.monotonic()
        last_exec: int | None = None

        # wait motion start; in simulation execId may stay -1 forever.
        start_wait_sec = min(0.6, max(0.2, timeout_sec))
        started = False
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= start_wait_sec:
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
            # Simulation / instant-return: assume success.
            return MoveResult(
                ok=True,
                assumed=True,
                started=False,
                timed_out=False,
                elapsed_sec=time.monotonic() - t0,
                exec_id=last_exec,
            )

        # wait finish
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= timeout_sec:
                return MoveResult(
                    ok=False,
                    assumed=False,
                    started=True,
                    timed_out=True,
                    elapsed_sec=elapsed,
                    exec_id=last_exec,
                    error=f"等待到位超时: {timeout_sec}s",
                )
            try:
                exec_id = int(self._mc.getExecId())
            except Exception:
                exec_id = -1
            last_exec = exec_id
            if exec_id == -1:
                return MoveResult(
                    ok=True,
                    assumed=False,
                    started=True,
                    timed_out=False,
                    elapsed_sec=elapsed,
                    exec_id=last_exec,
                )
            time.sleep(poll_sec)

    def move_line_to_pose(self, target_pose: Sequence[float]) -> MoveResult:
        if not self.logined or self._mc is None:
            return MoveResult(
                ok=False,
                assumed=False,
                started=False,
                timed_out=False,
                elapsed_sec=0.0,
                exec_id=None,
                error="未登录",
            )

        if len(list(target_pose)) != 6:
            return MoveResult(
                ok=False,
                assumed=False,
                started=False,
                timed_out=False,
                elapsed_sec=0.0,
                exec_id=None,
                error="target_pose 必须是 6 维 [x,y,z,rx,ry,rz]",
            )

        if self.motion.dry_run:
            return MoveResult(
                ok=True,
                assumed=True,
                started=False,
                timed_out=False,
                elapsed_sec=0.0,
                exec_id=None,
            )

        m = self.motion
        t0 = time.monotonic()

        # Handle queue full ret==2 with bounded retries.
        while True:
            try:
                ret = int(self._mc.moveLine(list(target_pose), float(m.move_line_speed), float(m.move_line_acc), 0, 0))
            except Exception as exc:
                return MoveResult(
                    ok=False,
                    assumed=False,
                    started=False,
                    timed_out=False,
                    elapsed_sec=time.monotonic() - t0,
                    exec_id=None,
                    error=f"moveLine 异常: {exc}",
                )

            if ret == 2:
                if time.monotonic() - t0 > 2.0:
                    return MoveResult(
                        ok=False,
                        assumed=False,
                        started=False,
                        timed_out=True,
                        elapsed_sec=time.monotonic() - t0,
                        exec_id=None,
                        error="运动队列持续满(返回2)，重试超时",
                    )
                time.sleep(0.05)
                continue

            if ret != 0:
                return MoveResult(
                    ok=False,
                    assumed=False,
                    started=False,
                    timed_out=False,
                    elapsed_sec=time.monotonic() - t0,
                    exec_id=None,
                    error=f"moveLine 返回错误码: {ret}",
                )
            break

        return self._wait_arrival_sim_safe(float(m.wait_timeout_sec))
