# ROS2 使用说明

## 0. 一键启动全套系统

默认启动完整链路，但机械臂执行层使用安全干跑模式：

```bash
cd ros2_ws
source install/setup.bash
ros2 launch vision_coordinate_bringup system.launch.py
```

等价的显式参数版本：

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  enable_yolo:=true \
  enable_v2b:=true \
  enable_readonly_state:=true \
  launch_rviz:=true \
  enable_arm:=true \
  arm_mode:=dry \
  enable_gripper:=true \
  enable_decision:=true \
  camera_preview:=off \
  config_path:=camera/camera_config.json \
  model_path:=yolo/model/yolo11s-seg.pt \
  executor_config_path:=aubo/control/aubo_config.json \
  decision_config:=sorting_decision/config/sorting_task.yaml
```

默认启动内容：

1. YOLO 节点：发布 `/vision/detections`
2. 视觉坐标转换节点：发布 `/vision/targets_base`
3. 只读关节状态 + `robot_state_publisher`：发布 `/joint_states`、`/tf`、`/tf_static`
4. `arm_executor`：默认 `arm_mode:=dry`，不调用 SDK
5. `gripper_controller`
6. `sorting_decision_node`：默认待命，不自动抓取
7. RViz

默认不启动：

1. `aubo_ros2_driver`

## 1. 常用启动方式

### 1.1 默认一键启动

```bash
ros2 launch vision_coordinate_bringup system.launch.py
```

### 1.2 只看视觉识别

不启用坐标转换、机械臂状态、RViz、执行层、夹爪和决策层：

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  enable_readonly_state:=false \
  launch_rviz:=false \
  enable_v2b:=false \
  enable_arm:=false \
  enable_gripper:=false \
  enable_decision:=false
```

### 1.3 只看机械臂状态 + RViz

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  enable_yolo:=false \
  enable_v2b:=false \
  enable_readonly_state:=true \
  launch_rviz:=true \
  enable_arm:=false \
  enable_gripper:=false \
  enable_decision:=false
```

### 1.4 启动完整链路但不打开 RViz

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  launch_rviz:=false \
  camera_preview:=off
```

### 1.5 打开 YOLO 预览

```bash
ros2 launch vision_coordinate_bringup system.launch.py camera_preview:=on
```

### 1.6 临时启用 AUBO ROS2 driver

```bash
ros2 launch vision_coordinate_bringup system.launch.py enable_aubo_driver:=true
```

启用 driver 后，launch 会跳过只读关节状态节点，避免重复发布 `/joint_states`。

## 2. 机械臂执行模式

```bash
ros2 launch vision_coordinate_bringup system.launch.py arm_mode:=dry
ros2 launch vision_coordinate_bringup system.launch.py arm_mode:=sim
ros2 launch vision_coordinate_bringup system.launch.py arm_mode:=real
```

含义：

1. `dry`：默认安全模式，`arm_executor` 只响应服务并打印目标，不调用 SDK。
2. `sim`：调用 AUBO SDK，按机器人当前仿真/实机环境执行。
3. `real`：调用 AUBO SDK 驱动真实机械臂，使用前必须确认现场安全。

实机执行常用命令：

```bash
ros2 launch vision_coordinate_bringup system.launch.py \
  arm_mode:=real \
  camera_preview:=off \
  config_path:=camera/camera_config.json \
  model_path:=yolo/model/yolo11s-seg.pt \
  executor_config_path:=aubo/control/aubo_config.json \
  decision_config:=sorting_decision/config/sorting_task.yaml
```

## 3. 关键参数

参数格式：

```bash
参数名:=参数值
```

常用参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `enable_yolo` | `true` | 是否启动 YOLO 检测节点。 |
| `enable_v2b` | `true` | 是否启动 `vision_to_base_node`。 |
| `enable_readonly_state` | `true` | 是否启动只读关节状态发布。 |
| `launch_rviz` | `true` | 是否启动 RViz。 |
| `enable_arm` | `true` | 是否启动 `arm_executor`。 |
| `arm_mode` | `dry` | `dry|sim|real`。 |
| `enable_gripper` | `true` | 是否启动夹爪服务节点。 |
| `enable_decision` | `true` | 是否启动分拣决策节点。 |
| `decision_config` | `sorting_decision/config/sorting_task.yaml` | 决策状态机配置。 |
| `camera_preview` | `off` | `on|off|ask`，是否打开 YOLO 预览。 |
| `enable_aubo_driver` | `false` | 是否启动 AUBO ROS2 driver。 |
| `config_path` | `camera/camera_config.json` | 相机配置。 |
| `model_path` | `yolo/model/yolo11s-seg.pt` | YOLO 模型。 |
| `executor_config_path` | `aubo/control/aubo_config.json` | AUBO SDK 连接配置。 |
| `gripper_config_path` | `gripper_controller/config/gripper_config.yaml` | 夹爪 IO 配置。 |

说明：

1. `sorting_decision_node` 是否自动执行抓放，由 `decision_config` 内 `runtime.auto_start` 决定。
2. 默认 `runtime.auto_start=false`，所以一键启动后不会自动动机械臂。

## 4. 分拣执行接口

查看分拣服务：

```bash
ros2 service list | grep sorting
```

手动执行一次：

```bash
ros2 service call /sorting/start_once std_srvs/srv/Trigger "{}"
```

启动循环：

```bash
ros2 service call /sorting/start_loop std_srvs/srv/Trigger "{}"
```

停止：

```bash
ros2 service call /sorting/stop std_srvs/srv/Trigger "{}"
```

查看状态：

```bash
ros2 topic echo /sorting/state
```

## 5. 编译

编译整个工作区：

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

单独编译一个包：

```bash
colcon build --symlink-install --packages-select 包名
```

编译某包及其依赖：

```bash
colcon build --symlink-install --packages-up-to 包名
```

## 6. 单独运行常用节点

单独运行 YOLO：

```bash
ros2 run yolo_coordinate_publisher yolo_node
```

YOLO 默认日志较少，单独调试时可打开运行日志：

```bash
ros2 run yolo_coordinate_publisher yolo_node --ros-args -p runtime_verbose:=true
```

单独运行视觉坐标转换：

```bash
ros2 run vision_coordinate_transformer vision_to_base_node
```

单独运行机械臂执行服务：

```bash
ros2 run arm_executor aubo_arm_executor_node --ros-args \
  -p dry_run:=true \
  -p aubo_config_path:=aubo/control/aubo_config.json
```

单独运行夹爪服务：

```bash
ros2 run gripper_controller aubo_gripper_service_node --ros-args \
  -p aubo_config_path:=aubo/control/aubo_config.json \
  -p gripper_config_path:=gripper_controller/config/gripper_config.yaml
```

单独运行决策层：

```bash
ros2 run sorting_decision sorting_decision_node --ros-args \
  -p config_path:=sorting_decision/config/sorting_task.yaml
```

## 7. 运行后检查

```bash
ros2 node list
ros2 topic list | grep -E "vision|sorting|joint_states|tf"
ros2 service list | grep -E "sorting|gripper|arm"

ros2 topic type /vision/detections
ros2 topic type /vision/targets_base
ros2 topic type /sorting/state
ros2 topic echo /sorting/state --once
```

预期：

1. `/vision/detections` -> `vision_interfaces/msg/Detection3DArray`
2. `/vision/targets_base` -> `vision_interfaces/msg/TargetBaseArray`
3. `/sorting/state` -> `std_msgs/msg/String`
4. 存在 `/sorting/start_once`、`/sorting/start_loop`、`/sorting/stop`
5. 存在 `/arm/move_tcp_pose`、`/arm/move_above`、`/arm/stop`
6. 存在 `/gripper/set_state`
