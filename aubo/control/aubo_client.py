#!/usr/bin/env python3
"""AUBO control pose capture helper."""

from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import pyaubo_sdk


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


@dataclass(frozen=True)
class PoseCaptureConfig:
    """Configuration loaded from JSON."""

    model: str
    ip: str
    port: int
    username: str
    password: str
    output_dir: Path
    log_level: str = "INFO"

    @classmethod
    def from_dict(cls, config: dict[str, Any], base_dir: Path) -> "PoseCaptureConfig":
        robot_cfg = config.get("robot", {})
        paths_cfg = config.get("paths", {})
        runtime_cfg = config.get("runtime", {})

        output_dir = Path(paths_cfg.get("output_dir", "output"))
        if not output_dir.is_absolute():
            output_dir = base_dir / output_dir

        return cls(
            model=normalize_robot_model(robot_cfg.get("model", "aubo_i10H")),
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=get_robot_port(robot_cfg, 30004),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
            output_dir=output_dir,
            log_level=str(runtime_cfg.get("log_level", "INFO")),
        )


def load_config(config_path: str | Path) -> dict[str, Any]:
    path = Path(config_path)
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


class AuboPoseClient:
    """Connect to an AUBO robot and capture pose data."""

    def __init__(self, config_path: str | Path) -> None:
        self.config_path = Path(config_path).resolve()
        self.config_dict = load_config(self.config_path)
        self.config = PoseCaptureConfig.from_dict(self.config_dict, self.config_path.parent)
        self.rpc_client = pyaubo_sdk.RpcClient()
        self.robot_name: str | None = None
        self.connected = False
        self.logined = False
        self.sample_index = 0
        self.session_started_at: str | None = None
        self.session_file_path: Path | None = None
        self.records: list[dict[str, Any]] = []
        self.config.output_dir.mkdir(parents=True, exist_ok=True)

    @staticmethod
    def _value_to_float_list(value: Any) -> list[Any] | None:
        if value is None:
            return None
        if isinstance(value, (list, tuple)):
            result: list[Any] = []
            for item in value:
                try:
                    result.append(float(item))
                except (TypeError, ValueError):
                    result.append(item)
            return result
        attrs = ["x", "y", "z", "rx", "ry", "rz"]
        if all(hasattr(value, attr) for attr in attrs):
            return [float(getattr(value, attr)) for attr in attrs]
        if hasattr(value, "__iter__"):
            try:
                return [float(item) for item in value]
            except Exception:
                return [float(x) if isinstance(x, (int, float)) else x for x in list(value)]
        return [float(value)] if isinstance(value, (int, float)) else [str(value)]

    @staticmethod
    def _format_pose_block(title: str, values: list[float] | None) -> str:
        if values is None:
            return f"{title}: None"
        return f"{title}: [{', '.join(str(v) for v in values)}]"

    def _ensure_session_file(self) -> Path:
        if self.session_file_path is None:
            self.session_started_at = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.session_file_path = self.config.output_dir / f"aubo_pose_{self.session_started_at}.txt"
            self._write_session_file()
            print(f"已创建记录文件: {self.session_file_path}")
        return self.session_file_path

    def _build_session_lines(self) -> list[str]:
        lines = [
            "=" * 72,
            f"session_started_at: {self.session_started_at}",
            f"robot_model: {self.config.model}",
            f"robot_ip: {self.config.ip}",
            f"robot_name: {self.robot_name}",
            f"record_count: {len(self.records)}",
            "=" * 72,
            "",
        ]

        for record in self.records:
            lines.extend(
                [
                    f"[record {record.get('sample_index')}]",
                    f"sample_index: {record.get('sample_index')}",
                    f"timestamp: {record.get('timestamp')}",
                    self._format_pose_block("tcp_pose", record.get("tcp_pose")),
                    self._format_pose_block("tool_pose", record.get("tool_pose")),
                    self._format_pose_block("target_tcp_pose", record.get("target_tcp_pose")),
                    self._format_pose_block("joint_positions", record.get("joint_positions")),
                    "json:",
                    json.dumps(record, ensure_ascii=False, indent=2),
                    f"[end record {record.get('sample_index')}]",
                    "",
                ]
            )

        if not self.records:
            lines.append("(no records)")

        return lines

    def _write_session_file(self) -> None:
        if self.session_file_path is None:
            return

        lines = self._build_session_lines()
        with self.session_file_path.open("w", encoding="utf-8") as f:
            f.write("\n".join(lines).rstrip() + "\n")

    def connect(self) -> bool:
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

        self.robot_name = robot_names[0]
        self.logined = True
        print(f"登录成功: {self.robot_name}")
        return True

    def get_pose_snapshot(self) -> dict[str, Any] | None:
        if not self.logined or not self.robot_name:
            print("机械臂尚未登录")
            return None

        robot_interface = self.rpc_client.getRobotInterface(self.robot_name)
        robot_state = robot_interface.getRobotState()

        snapshot = {
            "timestamp": datetime.now().isoformat(timespec="milliseconds"),
            "robot_model": self.config.model,
            "robot_ip": self.config.ip,
            "robot_name": self.robot_name,
            "tcp_pose": self._value_to_float_list(robot_state.getTcpPose()),
            "tool_pose": self._value_to_float_list(robot_state.getToolPose()),
            "target_tcp_pose": self._value_to_float_list(robot_state.getTargetTcpPose()),
            "joint_positions": self._value_to_float_list(robot_state.getJointPositions()),
        }
        return snapshot

    def save_snapshot(self, snapshot: dict[str, Any]) -> Path:
        file_path = self._ensure_session_file()

        record = dict(snapshot)
        record["sample_index"] = len(self.records) + 1
        self.records.append(record)
        self.sample_index = len(self.records)
        self._write_session_file()

        print(f"已保存第{record['sample_index']}次")
        return file_path

    def delete_last_snapshot(self) -> bool:
        if not self.records:
            print("没有可删除的记录")
            return False

        deleted = self.records.pop()
        self.sample_index = len(self.records)
        self._write_session_file()

        print(f"已删除第{deleted['sample_index']}次记录")
        if not self.records:
            print("当前已无记录")
        return True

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
