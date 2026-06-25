#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

import pyaubo_sdk


def load_robot_config(config_path: Path) -> dict:
    data = json.loads(config_path.read_text(encoding="utf-8"))
    robot = data.get("robot", {})
    return {
        "ip": str(robot.get("ip", "127.0.0.1")),
        "rpc_port": int(robot.get("rpc_port", 30004)),
        "username": str(robot.get("username", "aubo")),
        "password": str(robot.get("password", "123456")),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Toggle AUBO standard digital output pin periodically."
    )
    parser.add_argument(
        "--config",
        default="aubo/control/aubo_config.json",
        help="Path to config JSON (default: aubo/control/aubo_config.json)",
    )
    parser.add_argument(
        "--pin",
        type=int,
        default=0,
        help="Standard digital output pin index (default: 0)",
    )
    parser.add_argument(
        "--period",
        type=float,
        default=3.0,
        help="Toggle period in seconds (default: 2.0)",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="Number of toggles, 0 means run forever (default: 0)",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config = load_robot_config(Path(args.config))

    running = True

    def _handle_stop(_signum, _frame):
        nonlocal running
        running = False
        print("\nStopping toggle loop...")

    signal.signal(signal.SIGINT, _handle_stop)
    signal.signal(signal.SIGTERM, _handle_stop)

    cli = pyaubo_sdk.RpcClient()
    cli.connect(config["ip"], config["rpc_port"])
    if not cli.hasConnected():
        print("ERROR: failed to connect RPC server.")
        return 1

    cli.login(config["username"], config["password"])
    if not cli.hasLogined():
        print("ERROR: failed to login robot controller.")
        return 1

    robot_names = cli.getRobotNames()
    if not robot_names:
        print("ERROR: no robot name returned from controller.")
        return 1

    robot_name = robot_names[0]
    io = cli.getRobotInterface(robot_name).getIoControl()

    # Start from LOW, then flip state every cycle.
    state = False
    toggle_index = 0
    try:
        print(
            f'Connected to {config["ip"]}:{config["rpc_port"]}, '
            f'robot="{robot_name}", toggling DOUT{args.pin} every {args.period:.3f}s'
        )
        while running:
            state = not state
            io.setStandardDigitalOutput(args.pin, state)
            toggle_index += 1
            print(
                f"[{toggle_index}] DOUT{args.pin} -> {1 if state else 0}",
                flush=True,
            )

            if args.count > 0 and toggle_index >= args.count:
                break
            time.sleep(args.period)
    finally:
        # Best effort: leave pin LOW on exit.
        try:
            io.setStandardDigitalOutput(args.pin, False)
            print(f"DOUT{args.pin} reset to 0")
        except Exception:
            pass
        try:
            cli.logout()
        except Exception:
            pass
        try:
            cli.disconnect()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    sys.exit(main())
