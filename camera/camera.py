#!/usr/bin/env python3
"""使用控制库和配置文件连接相机。"""

from __future__ import annotations

import argparse
from pathlib import Path

from camera_controller import MechEyeController, load_config


def main() -> int:
    # 仅保留一个参数，入口更简洁。
    parser = argparse.ArgumentParser(description="Connect Mech-Eye camera from config.")
    parser.add_argument(
        "--config",
        default="camera_config.json",
        help="Path to JSON config file. Default: camera_config.json",
    )
    parser.add_argument(
        "--capture-depth-point",
        action="store_true",
        help="拍摄一张2D图并读取某个点深度值；不加该参数时进入实时预览。",
    )
    parser.add_argument(
        "--depth-x",
        type=int,
        default=None,
        help="深度查询点X坐标（像素列）。默认使用中心点。",
    )
    parser.add_argument(
        "--depth-y",
        type=int,
        default=None,
        help="深度查询点Y坐标（像素行）。默认使用中心点。",
    )
    args = parser.parse_args()

    # 默认优先按脚本目录解析配置，避免受当前工作目录影响。
    config_path = Path(args.config)
    if not config_path.is_absolute() and not config_path.exists():
        script_dir = Path(__file__).resolve().parent
        config_path = script_dir / config_path

    # 先检查配置文件是否存在，避免后续报错堆叠。
    if not config_path.exists():
        print(f"配置文件不存在: {config_path}")
        return 1

    # 按配置创建控制器。
    config = load_config(config_path)
    log_level = config.get("runtime", {}).get("log_level", "INFO")

    controller = MechEyeController(log_level=log_level)

    try:
        ok = controller.connect_from_config(config)
        if ok:
            print(f"连接成功: {controller.connected_ip} ({controller.connected_model})")
            if args.capture_depth_point:
                query_point = None
                if args.depth_x is not None and args.depth_y is not None:
                    query_point = (args.depth_x, args.depth_y)
                elif (args.depth_x is None) ^ (args.depth_y is None):
                    print("请同时设置 --depth-x 和 --depth-y，或都不设置（默认中心点）。")
                    return 4

                result = controller.capture_2d_and_depth_at_point(config, point=query_point)
                if result is None:
                    print("采集失败：未获取到图像或深度")
                    return 5

                point = result["point"]
                print(
                    f"单次采集成功: 图像={result['image_path']} 点=({point['x']},{point['y']}) 深度={result['depth_mm']:.3f} mm"
                )
                return 0

            print("进入实时界面：按 s 拍照，按 h 打印中心点深度，按 q 或 ESC 退出。")
            preview_ok = controller.preview_2d_live(config)
            return 0 if preview_ok else 3

        print("连接失败")
        return 2
    finally:
        if controller.connected_ip is not None:
            controller.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
