#!/usr/bin/env python3
"""将 eye_in_hand/output 下的会话 TXT 转为求解器可用的 JSON config。

功能：
- 独立 py 程序运行；启动后让用户选择要转换哪个 session。
- 输出名字固定；若已存在则覆盖。
- 输出放在“本脚本相对路径”的文件夹中。

输出位置：eye_in_hand/generated/handeye_samples.json
"""

from __future__ import annotations

import ast
import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any


OUTPUT_FILE_NAME = "handeye_samples.json"
OUTPUT_DIR_NAME = "generated"


@dataclass
class SessionInfo:
    index: int
    path: Path
    record_count: int | None
    session_started_at: str | None


def _atomic_write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, ensure_ascii=False, indent=2)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text + "\n", encoding="utf-8")
    tmp.replace(path)


def _try_parse_number(value: str) -> Any:
    lowered = value.strip().lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    if lowered == "none" or lowered == "null":
        return None
    try:
        if "." in value or "e" in value.lower():
            return float(value)
        return int(value)
    except Exception:
        return value


def _parse_list(value: str) -> list[float] | None:
    value = value.strip()
    if not value.startswith("["):
        return None
    try:
        parsed = ast.literal_eval(value)
        if isinstance(parsed, (list, tuple)):
            return [float(x) for x in parsed]
    except Exception:
        return None
    return None


def _scan_sessions(output_dir: Path) -> list[SessionInfo]:
    paths = sorted(output_dir.glob("eye_in_hand_*.txt"))
    sessions: list[SessionInfo] = []

    for i, path in enumerate(paths, start=1):
        record_count: int | None = None
        session_started_at: str | None = None
        try:
            # 只读头部，速度快
            head = path.read_text(encoding="utf-8").splitlines()[:30]
            for line in head:
                if line.startswith("session_started_at:"):
                    session_started_at = line.split(":", 1)[1].strip()
                if line.startswith("record_count:"):
                    record_count = int(line.split(":", 1)[1].strip())
        except Exception:
            pass

        sessions.append(SessionInfo(index=i, path=path, record_count=record_count, session_started_at=session_started_at))

    return sessions


def _prompt_choice(sessions: list[SessionInfo]) -> SessionInfo:
    if not sessions:
        raise RuntimeError("未找到任何会话 TXT：eye_in_hand/output/eye_in_hand_*.txt")

    print("\n可转换的会话文件：")
    for s in sessions:
        rc = "?" if s.record_count is None else str(s.record_count)
        started = "?" if s.session_started_at is None else s.session_started_at
        print(f"  [{s.index}] {s.path.name}  record_count={rc}  started_at={started}")

    while True:
        raw = input("\n请输入要转换的编号（例如 1）：").strip()
        if not raw:
            continue
        try:
            idx = int(raw)
        except ValueError:
            print("输入不是整数，请重试。")
            continue
        for s in sessions:
            if s.index == idx:
                return s
        print("编号不存在，请重试。")


def _parse_session_txt(path: Path) -> dict[str, Any]:
    # 解析格式来自 eye_in_hand_capture.py 的 EyeInHandSession._build_lines()
    meta: dict[str, Any] = {
        "source_session_file": str(path.resolve()),
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "schema_version": 1,
        "units": {
            "robot_position": "m",
            "robot_angles": "rad",
            "camera_tvec": "mm",
            "camera_rvec": "rad",
        },
    }

    records: list[dict[str, Any]] = []

    current: dict[str, Any] | None = None
    section: str | None = None

    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("session_started_at:"):
            meta["session_started_at"] = line.split(":", 1)[1].strip()
            continue
        if line.startswith("record_count:"):
            meta["source_record_count"] = int(line.split(":", 1)[1].strip())
            continue

        if line.startswith("[record "):
            current = {"camera": {}, "robot": {}}
            section = None
            continue

        if line.startswith("[end record"):
            if current is not None:
                records.append(current)
            current = None
            section = None
            continue

        if current is None:
            continue

        stripped = line.strip()
        if stripped == "camera:":
            section = "camera"
            continue
        if stripped == "robot:":
            section = "robot"
            continue

        if stripped.startswith("(none)"):
            # robot is None
            current["robot"] = None
            continue

        if ":" not in stripped:
            continue

        key, value = stripped.split(":", 1)
        key = key.strip()
        value = value.strip()

        # 尽量保留原始字段名
        parsed_list = _parse_list(value)
        if parsed_list is not None:
            parsed: Any = parsed_list
        else:
            parsed = _try_parse_number(value)

        if section == "camera":
            # tvec/rvec 保持为 list[float]（tvec 单位 mm）
            current["camera"][key] = parsed
        elif section == "robot":
            current["robot"][key] = parsed
        else:
            # record 顶层字段
            current[key] = parsed

    # 统计可用记录
    valid = 0
    for r in records:
        cam = r.get("camera") or {}
        rob = r.get("robot")
        if rob is None:
            continue
        if cam.get("solve_ok") is not True:
            continue
        if cam.get("rvec") is None or cam.get("tvec") is None:
            continue
        valid += 1

    meta["parsed_record_count"] = len(records)
    meta["valid_record_count"] = valid

    return {"meta": meta, "records": records}


def main() -> int:
    script_dir = Path(__file__).resolve().parent
    output_dir = script_dir / "output"
    if not output_dir.exists():
        # 兼容用户从仓库根目录运行
        output_dir = script_dir / "output"

    sessions = _scan_sessions(output_dir)
    chosen = _prompt_choice(sessions)

    data = _parse_session_txt(chosen.path)

    out_dir = script_dir / OUTPUT_DIR_NAME
    out_path = out_dir / OUTPUT_FILE_NAME
    _atomic_write_json(out_path, data)

    meta = data.get("meta", {})
    print("\n转换完成：")
    print(f"  输入: {chosen.path}")
    print(f"  输出: {out_path}")
    print(
        "  记录数: parsed={parsed} valid={valid} (solve_ok+robot+rvec/tvec)".format(
            parsed=meta.get("parsed_record_count"),
            valid=meta.get("valid_record_count"),
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
