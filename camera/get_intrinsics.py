#!/usr/bin/env python3
"""Connect Mech-Eye camera and persist intrinsics into config JSON."""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path
from typing import Any

from camera_controller import MechEyeController, load_config


def save_config(path: Path, config: dict[str, Any], backup: bool = True) -> None:
    """Write config atomically and optionally keep a backup copy."""
    if backup and path.exists():
        backup_path = path.with_suffix(path.suffix + ".bak")
        shutil.copy2(path, backup_path)

    text = json.dumps(config, ensure_ascii=False, indent=2)
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    tmp_path.write_text(text + "\n", encoding="utf-8")
    tmp_path.replace(path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Read Mech-Eye intrinsics and save to JSON config")
    parser.add_argument(
        "--config",
        default="camera_config.json",
        help="Path to config JSON. Default: camera_config.json",
    )
    parser.add_argument(
        "--ip",
        default="192.168.31.203",
        help="Camera IP address. Default: 192.168.31.203",
    )
    parser.add_argument(
        "--no-backup",
        action="store_true",
        help="Disable writing .bak backup file before overwrite",
    )
    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.is_absolute() and not config_path.exists():
        config_path = Path(__file__).resolve().parent / config_path

    if not config_path.exists():
        print(f"Config file not found: {config_path}")
        return 1

    config = load_config(config_path)
    camera_cfg = config.setdefault("camera", {})
    camera_cfg["ip"] = args.ip

    log_level = config.get("runtime", {}).get("log_level", "INFO")
    controller = MechEyeController(log_level=log_level)

    try:
        if not controller.connect_from_config(config):
            print(f"Failed to connect camera at {args.ip}")
            return 2

        intrinsics = controller.get_camera_intrinsics()
        if intrinsics is None:
            print("Failed to read camera intrinsics from SDK")
            return 3

        intrinsics["camera_ip"] = controller.connected_ip
        intrinsics["camera_model"] = controller.connected_model
        config["intrinsics"] = intrinsics

        save_config(config_path, config, backup=not args.no_backup)

        print("Intrinsics saved successfully")
        print(f"Config: {config_path}")
        print(
            "fx={fx:.6f}, fy={fy:.6f}, cx={cx:.6f}, cy={cy:.6f}".format(
                fx=intrinsics["fx"],
                fy=intrinsics["fy"],
                cx=intrinsics["cx"],
                cy=intrinsics["cy"],
            )
        )
        return 0
    finally:
        if controller.connected_ip is not None:
            controller.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
