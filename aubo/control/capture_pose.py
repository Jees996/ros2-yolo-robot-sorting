#!/usr/bin/env python3
"""Interactive AUBO pose sampler (control)."""

from __future__ import annotations

import argparse
from pathlib import Path

from aubo_client import AuboPoseClient


def print_help() -> None:
    print("命令: s=采样并保存, d=删除上一条记录, h=帮助, q=退出")


def main() -> int:
    parser = argparse.ArgumentParser(description="AUBO control pose capture tool")
    parser.add_argument(
        "--config",
        default="aubo_config.json",
        help="Path to JSON config file",
    )
    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.is_absolute() and not config_path.exists():
        config_path = Path(__file__).resolve().parent / config_path

    if not config_path.exists():
        print(f"配置文件不存在: {config_path}")
        return 1

    client = AuboPoseClient(config_path)

    try:
        if not client.connect():
            return 2
        if not client.login():
            return 3

        print_help()
        while True:
            command = input("请输入命令(s/d/h/q): ").strip().lower()
            if command == "s":
                snapshot = client.get_pose_snapshot()
                if snapshot is None:
                    print("采样失败")
                    continue
                file_path = client.save_snapshot(snapshot)
            elif command == "d":
                client.delete_last_snapshot()
            elif command == "h":
                print_help()
            elif command == "q":
                print("退出")
                return 0
            else:
                print("无效命令")
    finally:
        client.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
