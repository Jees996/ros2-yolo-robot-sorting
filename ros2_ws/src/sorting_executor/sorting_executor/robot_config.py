"""Minimal configuration helpers for the clean sorting executor base package."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any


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

    found = _find_upwards(Path(os.getcwd()), candidate)
    if found is not None:
        return found.resolve()

    found = _find_upwards(Path(__file__).resolve().parent, candidate)
    if found is not None:
        return found.resolve()

    return (Path(os.getcwd()) / candidate).resolve()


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
class AuboConnectionConfig:
    model: str
    ip: str
    port: int
    username: str
    password: str

    @classmethod
    def load(cls, config_path: str | Path) -> "AuboConnectionConfig":
        path = Path(config_path).resolve()
        with path.open("r", encoding="utf-8") as f:
            config_dict = json.load(f)

        robot_cfg = (
            config_dict.get("robot", {})
            if isinstance(config_dict.get("robot"), dict)
            else {}
        )

        return cls(
            model=normalize_robot_model(robot_cfg.get("model", "aubo_i10H")),
            ip=str(robot_cfg.get("ip", "192.168.31.200")),
            port=get_robot_port(robot_cfg, 30004),
            username=str(robot_cfg.get("username", "aubo")),
            password=str(robot_cfg.get("password", "123456")),
        )
