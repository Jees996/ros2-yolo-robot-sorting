#!/usr/bin/env python3
"""Interactive TCP translate jog (Base frame).

Controls:
- w/s: +Y / -Y
- a/d: -X / +X
- r/f: +Z / -Z
- p: print actual/planned pose
- h: help
- q: quit

Notes:
- In simulation the robot may not actually move; this tool maintains a planned pose so
  you can still verify command flow.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import math

from aubo_motion_client import AuboMotionClient


def _resolve_config_path(config_arg: str) -> Path:
    path = Path(config_arg)
    if not path.is_absolute() and not path.exists():
        path = Path(__file__).resolve().parent / path
    return path


def _fmt_pose(pose: list[float] | None) -> str:
    if pose is None:
        return "None"
    return "[" + ", ".join(f"{v:.6f}" for v in pose) + "]"


def _print_help(step_mm: float, max_offset_mm: float) -> None:
    print("AUBO TCP 小范围平移点动（Base 坐标系）")
    print(f"步长: {step_mm:.1f} mm | 最大偏移(每轴): {max_offset_mm:.1f} mm")
    print("按键:")
    print("  w/s : +Y / -Y")
    print("  a/d : -X / +X")
    print("  r/f : +Z / -Z")
    print("  u/o : -Roll / +Roll（绕X旋转）")
    print("  i/k : +Pitch / -Pitch（绕Y倾斜）")
    print("  j/l : -Yaw / +Yaw（绕Z旋转）")
    print("  p   : 打印实际/规划 TCP pose")
    print("  h   : 帮助")
    print("  q   : 退出")


def main() -> int:
    parser = argparse.ArgumentParser(description="AUBO TCP translate jog tool (Base frame)")
    parser.add_argument("--config", default="aubo_config.json", help="Path to JSON config")
    parser.add_argument("--dry-run", action="store_true", help="Do not send motion, only print target")
    args = parser.parse_args()

    config_path = _resolve_config_path(args.config)
    if not config_path.exists():
        print(f"配置文件不存在: {config_path}")
        return 1

    client = AuboMotionClient(config_path)

    try:
        if not client.connect():
            return 2
        if not client.login():
            return 3

        # allow CLI override
        if args.dry_run and not client.motion.dry_run:
            client.config = client.config.__class__(  # type: ignore[misc]
                model=client.config.model,
                ip=client.config.ip,
                port=client.config.port,
                rtde_port=client.config.rtde_port,
                username=client.config.username,
                password=client.config.password,
                output_dir=client.config.output_dir,
                log_level=client.config.log_level,
                motion=client.motion.__class__(
                    collision_level=client.motion.collision_level,
                    collision_stop_type=client.motion.collision_stop_type,
                    speed_fraction=client.motion.speed_fraction,
                    tcp_offset=client.motion.tcp_offset,
                    step_mm=client.motion.step_mm,
                    max_offset_mm=client.motion.max_offset_mm,
                    move_line_speed=client.motion.move_line_speed,
                    move_line_acc=client.motion.move_line_acc,
                    wait_timeout_sec=client.motion.wait_timeout_sec,
                    dry_run=True,
                ),
            )

        client.configure_motion()

        actual0 = client.get_tcp_pose()
        if actual0 is None:
            print("无法读取初始 TCP pose（仿真/未就绪？）")
            # still allow planned-only operation
            actual0 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        start_pose = list(actual0)
        planned_pose = list(actual0)

        step_m = float(client.motion.step_mm) / 1000.0
        max_m = float(client.motion.max_offset_mm) / 1000.0

        # 姿态点动步长（度）：用于 roll/pitch/yaw 小角度旋转/倾斜。
        # 说明：AUBO pose=[x,y,z,rx,ry,rz] 的 rx/ry/rz 通常是弧度制欧拉角，但不同固件也可能是其他表示。
        # 这里按“弧度增量”直接叠加，适合小角度点动。
        rot_step_deg = 5.0
        rot_step_rad = rot_step_deg * math.pi / 180.0

        _print_help(client.motion.step_mm, client.motion.max_offset_mm)
        print(f"start_tcp_pose: {_fmt_pose(start_pose)}")
        print(f"dry_run={client.motion.dry_run}")

        while True:
            cmd = input("请输入命令(w/s/a/d/r/f/u/o/i/k/j/l/p/h/q): ").strip().lower()
            if not cmd:
                continue

            if cmd == "q":
                print("退出")
                return 0
            if cmd == "h":
                _print_help(client.motion.step_mm, client.motion.max_offset_mm)
                continue
            if cmd == "p":
                actual = client.get_tcp_pose()
                print(f"actual_tcp_pose : {_fmt_pose(actual)}")
                print(f"planned_tcp_pose: {_fmt_pose(planned_pose)}")
                dx = (planned_pose[0] - start_pose[0]) * 1000.0
                dy = (planned_pose[1] - start_pose[1]) * 1000.0
                dz = (planned_pose[2] - start_pose[2]) * 1000.0
                print(f"planned_offset_mm: dx={dx:.1f}, dy={dy:.1f}, dz={dz:.1f}")

                droll = (planned_pose[3] - start_pose[3]) * 180.0 / math.pi
                dpitch = (planned_pose[4] - start_pose[4]) * 180.0 / math.pi
                dyaw = (planned_pose[5] - start_pose[5]) * 180.0 / math.pi
                print(f"planned_rot_offset_deg: roll={droll:.1f}, pitch={dpitch:.1f}, yaw={dyaw:.1f}")

                col = client.is_collision_occurred()
                if col is not None:
                    print(f"collision_flag: {col}")
                continue

            dx = dy = dz = 0.0
            droll = dpitch = dyaw = 0.0
            if cmd == "w":
                dy = +step_m
            elif cmd == "s":
                dy = -step_m
            elif cmd == "a":
                dx = -step_m
            elif cmd == "d":
                dx = +step_m
            elif cmd == "r":
                dz = +step_m
            elif cmd == "f":
                dz = -step_m
            elif cmd == "u":
                droll = -rot_step_rad
            elif cmd == "o":
                droll = +rot_step_rad
            elif cmd == "i":
                dpitch = +rot_step_rad
            elif cmd == "k":
                dpitch = -rot_step_rad
            elif cmd == "j":
                dyaw = -rot_step_rad
            elif cmd == "l":
                dyaw = +rot_step_rad
            else:
                print("无效命令")
                continue

            candidate = list(planned_pose)
            candidate[0] += dx
            candidate[1] += dy
            candidate[2] += dz
            candidate[3] += droll
            candidate[4] += dpitch
            candidate[5] += dyaw

            off_x = candidate[0] - start_pose[0]
            off_y = candidate[1] - start_pose[1]
            off_z = candidate[2] - start_pose[2]

            if max(abs(off_x), abs(off_y), abs(off_z)) > max_m:
                print(
                    "超出最大允许偏移(每轴)，拒绝执行: "
                    f"dx={off_x*1000.0:.1f}mm, dy={off_y*1000.0:.1f}mm, dz={off_z*1000.0:.1f}mm, "
                    f"max={client.motion.max_offset_mm:.1f}mm"
                )
                continue

            planned_pose = candidate

            if client.motion.dry_run:
                print(f"[dry_run] target_pose: {_fmt_pose(planned_pose)}")
                continue

            result = client.move_line_to_pose(planned_pose)
            print(
                "moveLine: "
                + ("OK" if result.ok else "FAIL")
                + (" assumed" if result.assumed else "")
                + (" timeout" if result.timed_out else "")
                + f" started={result.started} execId={result.exec_id} elapsed={result.elapsed_sec:.3f}s"
            )
            if result.error:
                print(f"error: {result.error}")

    finally:
        client.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
