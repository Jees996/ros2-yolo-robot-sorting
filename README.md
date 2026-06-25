# ROS2 YOLO Sorting System

基于 Mech-Eye 相机、YOLO 实例分割、ROS2 坐标转换、AUBO 机械臂和 IO 夹爪控制的视觉分拣系统。

本开源版本保留了可运行主链路、配置文件、训练后的模型权重、训练结果图和示例采集/标定数据。机械臂、相机、夹爪、手眼标定和作业空间参数仍是原项目当前配置，迁移到新设备前需要按本地环境修改。

## 项目实现了什么

系统主链路如下：

```text
Mech-Eye 相机采集
  -> YOLO 实例分割检测
  -> 目标三维点发布
  -> camera 坐标系到 robot base 坐标系转换
  -> 分拣决策状态机
  -> AUBO 机械臂 TCP 位姿执行
  -> 夹爪 IO 控制
```

核心能力：

1. 从 Mech-Eye 相机采集 2D/深度数据，并结合 YOLO 分割模型输出目标中心点和深度。
2. 发布 ROS2 视觉检测消息 `/vision/detections`。
3. 使用手眼标定结果将目标从相机坐标系转换到机械臂 base 坐标系，发布 `/vision/targets_base`。
4. 根据目标类别、置信度、稳定性、抓取区域和放置位配置执行分拣状态机。
5. 通过 AUBO SDK 或 ROS2 driver 相关组件执行机械臂 TCP 运动。
6. 通过 AUBO 数字 IO 控制夹爪打开、关闭和断电。
7. 支持默认安全干跑模式 `arm_mode:=dry`，便于先验证 ROS2 链路和视觉输出。

## 开源内容

本目录以 `open_source/` 作为开源项目根目录，当前包含：

```text
open_source/
├── README.md                         # 项目入口说明
├── How to use.md                     # 本地编译、启动和常用命令
├── HARDWARE_CONFIGURATION_LOCATIONS.md # 机械臂/相机/夹爪/标定参数修改位置
├── TOPIC_INVENTORY.md                # ROS2 topic、service 和接口清单
├── requirements.txt                  # Python 依赖参考
├── aubo/                             # AUBO SDK 控制脚本和连接配置
├── camera/                           # Mech-Eye 相机采集、配置、标定板检测工具
├── eye_in_hand/                      # 手眼标定采集、样本转换和求解结果
├── yolo/                             # YOLO 推理流程、训练脚本、模型和训练结果
└── ros2_ws/                          # ROS2 工作区源码
```

### ROS2 包

`ros2_ws/src/` 中保留主链路需要的包：

| 包名 | 作用 |
| --- | --- |
| `vision_coordinate_bringup` | 系统一键启动入口，编排视觉、坐标转换、机械臂、夹爪、决策和 RViz。 |
| `yolo_coordinate_publisher` | 相机采集、YOLO 分割推理和三维检测结果发布。 |
| `vision_coordinate_transformer` | 将相机坐标系目标转换到机械臂 base 坐标系。 |
| `sorting_decision` | 分拣任务状态机，负责目标选择、稳定性判断、抓取和放置流程。 |
| `arm_executor` | AUBO TCP 位姿执行服务，支持 `dry`、`sim`、`real` 模式。 |
| `gripper_controller` | AUBO 数字 IO 夹爪服务。 |
| `sorting_executor` | 只读关节状态发布和执行相关辅助模块。 |
| `vision_interfaces` | 视觉检测和坐标转换结果消息定义。 |
| `sorting_interfaces` | 机械臂移动和夹爪控制服务定义。 |
| `aubo_ros2_driver` | AUBO ROS2 driver 相关源码，可按需启用。 |
| `aubo_description` | AUBO URDF、mesh 和 RViz 资源。 |
| `aubo_msgs`、`aubo_dashboard_msgs` | AUBO 相关消息和服务定义。 |

### 模型与结果资产

当前开源副本包含训练后的 YOLO 权重和训练结果资产：

1. `yolo/model/best.pt`
2. `yolo/model/yolo11s-seg.pt`
3. `yolo/runs/segment/runs/train/brake_seg_s2/weights/best.pt`
4. `yolo/runs/segment/runs/train/brake_seg_s2/weights/last.pt`
5. `yolo/runs/segment/runs/train/brake_seg_s2/*.png`
6. `yolo/runs/segment/runs/train/brake_seg_s2/*.jpg`
7. `yolo/output/`、`yolo/Image/`、`camera/image/`、`camera/output/` 中的示例输出和采集结果

这些资产用于复现实验结果和理解模型输出形式。若在自己的项目中使用，请确认数据、模型和第三方依赖的授权边界。

## 未直接打包的内容

以下内容作为外部环境或第三方依赖处理：

1. AUBO Python/C++ SDK。
2. Mech-Eye SDK。
3. ROS2 运行环境和 colcon 构建工具。
4. Ultralytics/YOLO、OpenCV、PyTorch 等 Python 依赖。
5. 真实工位的接线表、安全规范和设备操作权限。

依赖安装可先参考 `requirements.txt`，但该文件来自当前开发环境，正式部署时建议按目标系统重新整理 Python 环境。

## 本地部署从哪里开始

建议按这个顺序阅读：

1. `HARDWARE_CONFIGURATION_LOCATIONS.md`

   先确认需要按本地环境修改哪些硬件参数，包括机械臂 IP、端口、账号密码、相机 IP、相机内参、手眼矩阵、夹爪 IO pin、抓取区域和放置位。

2. `How to use.md`

   查看编译、启动、常用 launch 参数、机械臂执行模式和运行后检查命令。日常本地运行主要参考这份文档。

3. `TOPIC_INVENTORY.md`

   调试 ROS2 topic、service、消息类型和系统接口时参考这份清单。

## 快速启动参考

进入开源项目根目录后，构建 ROS2 工作区：

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

默认启动完整链路。默认机械臂执行模式为安全干跑，不直接驱动实机：

```bash
ros2 launch vision_coordinate_bringup system.launch.py
```

手动触发一次分拣：

```bash
ros2 service call /sorting/start_once std_srvs/srv/Trigger "{}"
```

循环分拣：

```bash
ros2 service call /sorting/start_loop std_srvs/srv/Trigger "{}"
```

停止分拣：

```bash
ros2 service call /sorting/stop std_srvs/srv/Trigger "{}"
```

启用真实机械臂前，必须先核对 `HARDWARE_CONFIGURATION_LOCATIONS.md` 中列出的设备参数，并确认现场安全：

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  arm_mode:=real \
  camera_preview:=off \
  config_path:=camera/camera_config.json \
  model_path:=yolo/model/yolo11s-seg.pt \
  executor_config_path:=aubo/control/aubo_config.json \
  decision_config:=sorting_decision/config/sorting_task.yaml
```

## 关键配置

| 配置文件 | 作用 |
| --- | --- |
| `camera/camera_config.json` | Mech-Eye 相机 IP、型号、曝光、输出目录、内参和 YOLO 参数。 |
| `aubo/control/aubo_config.json` | AUBO 连接、账号密码、端口和运动相关配置。 |
| `eye_in_hand/output/handeye_result.json` | 手眼标定结果，用于 camera -> base 坐标转换。 |
| `ros2_ws/src/sorting_decision/config/sorting_task.yaml` | 分拣目标、稳定性阈值、抓取/放置位姿和作业空间。 |
| `ros2_ws/src/gripper_controller/config/gripper_config.yaml` | 夹爪 IO pin、有效电平、动作模式和断电保护策略。 |
| `ros2_ws/src/vision_coordinate_bringup/launch/system.launch.py` | 系统总启动入口和 launch 参数默认值。 |

## 安全说明

1. 首次运行建议使用默认 `arm_mode:=dry`，确认相机、YOLO、ROS2 topic/service 和坐标转换正常后再接入实机。
2. 切换到 `arm_mode:=real` 前，必须确认机械臂工作空间、夹爪 IO、电气接线、急停和人员安全。
3. 当前仓库保留了原项目中的真实设备参数和标定结果。其他用户部署时不应直接复用这些值，应按自己的设备重新配置和标定。
4. 训练模型和示例图片已随开源副本保留。公开分发前请确认模型、数据和第三方 SDK 的授权要求。
