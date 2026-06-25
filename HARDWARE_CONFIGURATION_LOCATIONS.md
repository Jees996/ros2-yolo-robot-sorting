# Hardware Configuration Locations / 硬件配置修改位置

This file lists where users should edit robot, camera, gripper and calibration parameters after copying the project to their own environment.
Values in the copied project are intentionally kept unchanged in this step.

本文档列出用户把项目复制到自己环境后，需要修改机械臂、相机、夹爪和标定参数的位置。
当前步骤按要求保留副本中的原始值，不做替换。

## Robot Connection / 机械臂连接

| Path / 路径 | Fields or arguments to edit / 需要修改的字段或参数 | Notes / 说明 |
| --- | --- | --- |
| `aubo/control/aubo_config.json` | `robot.model`, `robot.ip`, `robot.rpc_port`, `robot.rtde_port`, `robot.username`, `robot.password` | Main AUBO SDK config used by local control scripts and executor components. / 本地控制脚本和执行器组件使用的主要 AUBO SDK 配置。 |
| `ros2_ws/src/vision_coordinate_bringup/launch/system.launch.py` | `aubo_type`, `robot_ip`, `rpc_port`, `rtde_port`, `username`, `password`, `executor_config_path` | System-level launch defaults for the integrated ROS2 workflow. / ROS2 集成流程的系统级 launch 默认参数。 |
| `ros2_ws/src/aubo_ros2_driver/launch/aubo_control.launch.py` | `robot_ip`, `rpc_port`, `rtde_port`, `username`, `password`, `aubo_type` | AUBO ROS2 driver launch arguments. / AUBO ROS2 驱动 launch 参数。 |
| `ros2_ws/src/aubo_description/urdf/xacro/inc/aubo.ros2_control.xacro` | `robot_ip`, `rpc_port`, `rtde_port`, `username`, `password`, `aubo_type` | Hardware interface parameters passed into ros2_control. / 传入 ros2_control 的硬件接口参数。 |
| `ros2_ws/src/aubo_description/urdf/xacro/inc/aubo_ros2.xacro` | `robot_ip`, `rpc_port`, `rtde_port`, `username`, `password` | Robot description launch/xacro defaults. / 机械臂描述文件中的 launch/xacro 默认值。 |
| `ros2_ws/src/aubo_ros2_driver/include/aubo_hardware_interface.h` and `ros2_ws/src/aubo_ros2_driver/src/aubo_hardware_interface.cpp` | Default robot IP, ports and credentials. / 默认机械臂 IP、端口和凭据。 | C++ fallback defaults used when hardware parameters are not supplied. / 未传入硬件参数时使用的 C++ 兜底默认值。 |
| `ros2_ws/src/arm_executor/arm_executor/aubo_arm_executor_node.py` | Defaults read from `aubo_config.json`. / 默认读取 `aubo_config.json`。 | Update the JSON first; code fallbacks should match deployment policy. / 优先修改 JSON；代码兜底值应与部署策略一致。 |
| `ros2_ws/src/sorting_executor/sorting_executor/robot_config.py` | Defaults read from `aubo_config.json`. / 默认读取 `aubo_config.json`。 | Sorting executor robot connection config. / 分拣执行器的机械臂连接配置。 |

## Camera Connection and Intrinsics / 相机连接与内参

| Path / 路径 | Fields or arguments to edit / 需要修改的字段或参数 | Notes / 说明 |
| --- | --- | --- |
| `camera/camera_config.json` | `camera.ip`, `camera.model`, `camera_ip`, `camera_model`, exposure settings, intrinsics and paths. / `camera.ip`、`camera.model`、`camera_ip`、`camera_model`、曝光参数、内参和路径。 | Primary Mech-Eye camera config. Re-capture intrinsics for each camera and lens setup. / Mech-Eye 主相机配置。每台相机和镜头组合都应重新采集内参。 |
| `camera/get_intrinsics.py` | Default CLI camera IP. / CLI 默认相机 IP。 | Helper script default only. Prefer passing the target camera IP explicitly. / 仅为辅助脚本默认值，建议显式传入目标相机 IP。 |
| `ros2_ws/src/vision_coordinate_bringup/launch/system.launch.py` | `config_path`, `model_path`, `output_dir`, YOLO thresholds. / `config_path`、`model_path`、`output_dir` 和 YOLO 阈值。 | Launch-level camera and YOLO parameters. / launch 层面的相机与 YOLO 参数。 |
| `yolo/mecheye_yolo_pipeline.py` | Camera config path, model path and output directory arguments. / 相机配置路径、模型路径和输出目录参数。 | Runtime pipeline resolves these values from CLI/ROS parameters and config files. / 运行时流程会从 CLI/ROS 参数和配置文件解析这些值。 |

## Calibration and Workspace / 标定与作业空间

| Path / 路径 | Fields or data to update / 需要更新的字段或数据 | Notes / 说明 |
| --- | --- | --- |
| `eye_in_hand/output/handeye_result.json` | Hand-eye matrix and source sample path. / 手眼矩阵和源样本路径。 | Must be regenerated for each robot-camera mounting. / 每次更换机械臂-相机安装关系后都必须重新生成。 |
| `eye_in_hand/generated/handeye_samples.json` | Captured robot poses, board poses and source session path. / 采集到的机械臂位姿、标定板位姿和源会话路径。 | Generated from calibration sessions; do not reuse across different cells. / 由标定会话生成，不应跨不同工作站复用。 |
| `eye_in_hand/output/*.txt` | Captured TCP poses, joint values, robot IP and session records. / 采集到的 TCP 位姿、关节值、机械臂 IP 和会话记录。 | Raw calibration or pose capture logs. / 原始标定或位姿采集日志。 |
| `ros2_ws/src/vision_coordinate_transformer/vision_coordinate_transformer/vision_to_base_node.py` | Default hand-eye result path. / 默认手眼结果路径。 | Replace hardcoded path with the local result file or launch/config value. / 应替换为本地结果文件或 launch/config 参数。 |
| `ros2_ws/src/vision_coordinate_bringup/launch/system.launch.py` | `handeye_path` parameter. / `handeye_path` 参数。 | Integrated launch path to the hand-eye result. / 集成 launch 中使用的手眼结果路径。 |
| `ros2_ws/src/sorting_decision/config/sorting_task.yaml` | `target`, `motion`, `pick_area`, `pick_rpy`, `observe_pose`, `place_safe_pose`, `place_down_pose`, `place_area` | Site-specific task, workspace and placement configuration. / 现场专用的任务、作业空间和放置位配置。 |

## Gripper and IO / 夹爪与 IO

| Path / 路径 | Fields to edit / 需要修改的字段 | Notes / 说明 |
| --- | --- | --- |
| `ros2_ws/src/gripper_controller/config/gripper_config.yaml` | `backend`, `io_domain`, `active_high`, `open_pin`, `close_pin`, `lock_pin`, `release_pin`, timing and shutdown flags. / `backend`、`io_domain`、`active_high`、`open_pin`、`close_pin`、`lock_pin`、`release_pin`、动作时序和关机保护选项。 | Map these values to the actual wiring table before enabling real IO. / 启用真实 IO 前必须按实际接线表映射。 |
| `aubo/control/aubo_config.json` | Gripper/IO section values such as pin numbers, active level and action delays. / 夹爪/IO 段中的 pin 号、有效电平和动作延时。 | Local AUBO SDK scripts may use these values directly. / 本地 AUBO SDK 脚本可能直接使用这些值。 |
| `ros2_ws/src/gripper_controller/gripper_controller/aubo_gripper_service_node.py` | Config fallbacks and IO behavior. / 配置兜底值和 IO 行为。 | Keep fallback defaults aligned with the YAML config. / 兜底默认值应与 YAML 配置保持一致。 |
| `ros2_ws/src/sorting_executor/sorting_executor/gripper_backend.py` | Config fallbacks and IO behavior. / 配置兜底值和 IO 行为。 | Sorting executor gripper backend. / 分拣执行器的夹爪后端。 |

## Model and Data Assets / 模型与数据资产

| Path / 路径 | What to set / 需要设置的内容 | Notes / 说明 |
| --- | --- | --- |
| `yolo/model/*.pt` | Runtime model file. / 运行时模型文件。 | Use the trained model intended for the target object classes. / 使用与目标类别匹配的训练模型。 |
| `yolo/Code/train_model.py` | Training model path and dataset YAML path. / 训练模型路径和数据集 YAML 路径。 | Current absolute paths are from the original training workstation. / 当前绝对路径来自原始训练工作站。 |
| `yolo/Code/predict_dataset.py` | Model path and source image directory. / 模型路径和源图片目录。 | Current absolute paths are from the original training workstation. / 当前绝对路径来自原始训练工作站。 |
| `yolo/runs/**`, `yolo/output/**`, `camera/image/**`, `camera/output/**` | Training and capture outputs. / 训练与采集输出。 | Validate that these assets are intended for public release. / 公开前确认这些资产确实可以发布。 |
