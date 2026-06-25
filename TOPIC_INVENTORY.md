# ROS2 Topic and Service Inventory

> 更新时间：2026-06-25  
> 统计范围：`open_source/ros2_ws/src` 中当前保留的 ROS2 包，以及 `vision_coordinate_bringup/launch/system.launch.py`。  
> 统计方式：静态核对源码中的 `create_publisher`、`create_subscription`、`create_service`、`create_client`、接口定义和 launch 参数。  
> 说明：本文列出本项目自研主链路和可选 AUBO 组件的关键接口。启动 ros2_control、RViz、TF、controller manager 或第三方驱动后，运行时还会出现更多标准 ROS2 话题和服务。

## 1. Main Data Flow

主链路数据流：

```text
/vision/detections
  -> vision_to_base_node
  -> /vision/targets_base
  -> sorting_decision_node
  -> /arm/move_tcp_pose + /gripper/set_state
```

默认系统入口：

```bash
ros2 launch vision_coordinate_bringup system.launch.py
```

默认启动后，主链路通常包含：

1. YOLO 视觉节点：发布 `/vision/detections`。
2. 坐标转换节点：订阅 `/vision/detections`，发布 `/vision/targets_base`。
3. 分拣决策节点：订阅 `/vision/targets_base`，发布 `/sorting/state`，提供分拣启动/停止服务。
4. 机械臂执行节点：提供 `/arm/move_above`、`/arm/move_tcp_pose`、`/arm/stop`。
5. 夹爪控制节点：提供 `/gripper/set_state`。
6. 只读关节状态节点或 AUBO driver：发布 `/joint_states`，并配合 TF/RViz 使用。

## 2. Nodes

| Node name | Package / executable | Default launch condition | Role |
| --- | --- | --- | --- |
| `yolo_vision_node` | `yolo_coordinate_publisher / yolo_node` | `enable_yolo:=true` | Mech-Eye 采集、YOLO 分割推理、发布三维检测结果。 |
| `vision_to_base_node` | `vision_coordinate_transformer / vision_to_base_node` | `enable_v2b:=true`，且有 YOLO 和 TF 来源 | 将相机坐标系目标转换为机械臂 base 坐标系目标。 |
| `sorting_decision_node` | `sorting_decision / sorting_decision_node` | `enable_decision:=true` | 分拣状态机，调用机械臂和夹爪服务。 |
| `aubo_arm_executor_node` | `arm_executor / aubo_arm_executor_node` | `enable_arm:=true` | AUBO TCP 位姿执行服务，支持 `dry|sim|real`。 |
| `aubo_gripper_service_node` | `gripper_controller / aubo_gripper_service_node` | `enable_gripper:=true` | AUBO 数字 IO 夹爪服务。 |
| `aubo_joint_state_publisher_node` | `sorting_executor / aubo_joint_state_publisher_node` | `enable_aubo_driver:=false` 且 `enable_readonly_state:=true` | 通过 AUBO SDK 只读发布 `/joint_states`。 |
| `robot_state_publisher` | `robot_state_publisher` | 只读状态链路启用时 | 发布机器人 TF。 |
| `static_transform_publisher` | `tf2_ros` | 只读状态链路启用时 | 发布 `world -> base_link` 静态 TF。 |
| AUBO driver nodes | `aubo_ros2_driver` | `enable_aubo_driver:=true` | 启动 ros2_control/AUBO driver 链路。 |

## 3. Main Topics

| Topic | Direction | Publisher | Subscriber | Type | Description |
| --- | --- | --- | --- | --- | --- |
| `/vision/detections` | publish / subscribe | `yolo_vision_node` | `vision_to_base_node` | `vision_interfaces/msg/Detection3DArray` | YOLO 分割后的三维检测结果。默认坐标系为相机坐标系，点位单位为 m。 |
| `/vision/targets_base` | publish / subscribe | `vision_to_base_node` | `sorting_decision_node` | `vision_interfaces/msg/TargetBaseArray` | 转换到机械臂 base 坐标系下的目标结果。 |
| `/sorting/state` | publish | `sorting_decision_node` | 无项目内显式订阅 | `std_msgs/msg/String` | 分拣状态机状态，例如 `IDLE`、`WAIT_TARGET`、`MOVE_PICK_DOWN`、`ERROR`。 |
| `/joint_states` | publish | `aubo_joint_state_publisher_node` 或 ros2_control | `robot_state_publisher`、RViz 等 | `sensor_msgs/msg/JointState` | 六轴关节状态。只读模式由本项目节点发布；driver 模式由 ros2_control 链路发布。 |
| `/tf` | publish | `robot_state_publisher`、AUBO driver 等 | RViz、TF buffer | `tf2_msgs/msg/TFMessage` | 动态坐标变换。 |
| `/tf_static` | publish | `static_transform_publisher`、`robot_state_publisher` | RViz、TF buffer | `tf2_msgs/msg/TFMessage` | 静态坐标变换。 |

## 4. Message Definitions

### `Detection3DArray`

```text
std_msgs/Header header
Detection3D[] detections
```

### `Detection3D`

```text
int32 index
string class_name
float64 confidence
float64 center_u
float64 center_v
geometry_msgs/Point camera_point
float64 depth
```

字段说明：

| Field | Meaning |
| --- | --- |
| `index` | 当前帧检测数组中的目标编号。 |
| `class_name` | 目标类别，例如 `brake`。 |
| `confidence` | 检测置信度。 |
| `center_u`, `center_v` | 目标中心点像素坐标，单位 pixel。 |
| `camera_point` | 相机坐标系下的三维点，单位 m。 |
| `depth` | 深度值，单位 m，通常与 `camera_point.z` 对应。 |

### `TargetBaseArray`

```text
std_msgs/Header header
TargetBase[] targets
```

### `TargetBase`

```text
int32 index
string class_name
float64 confidence
geometry_msgs/Point camera_point
geometry_msgs/Point base_point
```

字段说明：

| Field | Meaning |
| --- | --- |
| `index` | 继承自原始检测目标的编号。 |
| `class_name` | 目标类别。 |
| `confidence` | 检测置信度。 |
| `camera_point` | 相机坐标系下的位置，单位 m。 |
| `base_point` | 机械臂 base 坐标系下的位置，单位 m。 |

## 5. Main Services

| Service | Provider | Client | Type | Purpose |
| --- | --- | --- | --- | --- |
| `/sorting/start_once` | `sorting_decision_node` | 用户/脚本 | `std_srvs/srv/Trigger` | 启动一次抓取-放置流程。 |
| `/sorting/start_loop` | `sorting_decision_node` | 用户/脚本 | `std_srvs/srv/Trigger` | 启动循环分拣流程。 |
| `/sorting/stop` | `sorting_decision_node` | 用户/脚本 | `std_srvs/srv/Trigger` | 请求停止当前分拣流程，并尝试停止机械臂和关闭夹爪。 |
| `/arm/move_above` | `aubo_arm_executor_node` | 调试工具/兼容接口 | `sorting_interfaces/srv/MoveAbove` | 移动到目标点上方。 |
| `/arm/move_tcp_pose` | `aubo_arm_executor_node` | `sorting_decision_node` | `sorting_interfaces/srv/MoveTcpPose` | 移动到指定 TCP 六维位姿。主流程使用该服务。 |
| `/arm/stop` | `aubo_arm_executor_node` | `sorting_decision_node`、用户/脚本 | `std_srvs/srv/Trigger` | 停止机械臂运动。 |
| `/gripper/set_state` | `aubo_gripper_service_node` | `sorting_decision_node` | `sorting_interfaces/srv/SetGripper` | 控制夹爪 `open`、`close`、`off`。 |

### `MoveTcpPose`

```text
float64 x
float64 y
float64 z
float64 rx
float64 ry
float64 rz
---
bool success
string message
```

### `MoveAbove`

```text
geometry_msgs/Point target
float64 approach_height
---
bool success
string message
```

### `SetGripper`

```text
string command
---
bool success
string message
```

`SetGripper.command` 当前主流程使用：

| Command | Meaning |
| --- | --- |
| `open` | 打开夹爪。 |
| `close` | 闭合夹爪。 |
| `off` | 关闭夹爪 IO 输出或进入安全断电状态。 |

## 6. Optional and Auxiliary Interfaces

### AUBO JSON-RPC helper

`aubo_ros2_driver/scripts/aubo_client_node.py` 提供：

| Service | Provider | Type | When used |
| --- | --- | --- | --- |
| `jsonrpc_service` | `aubo_client_node` | `aubo_msgs/srv/JsonRpc` | 手动启动 `aubo_ros2_driver/launch/aubo_client.launch.py` 时使用。 |

该服务不是默认 `system.launch.py` 主链路的一部分。

### Legacy gripper source kept in `sorting_executor`

`sorting_executor/sorting_executor/gripper_node.py` 源码中保留以下接口：

| Topic / Service | Type | Status |
| --- | --- | --- |
| `/sorting/gripper/state` | `std_msgs/msg/String` | 源码保留，但当前 `sorting_executor/setup.py` 未注册该节点为 console script，默认 launch 不启动。 |
| `/sorting/gripper/open` | `std_srvs/srv/Trigger` | 同上。 |
| `/sorting/gripper/close` | `std_srvs/srv/Trigger` | 同上。 |
| `/sorting/gripper/lock` | `std_srvs/srv/Trigger` | 同上。 |
| `/sorting/gripper/release` | `std_srvs/srv/Trigger` | 同上。 |

当前推荐使用 `gripper_controller` 包提供的 `/gripper/set_state`。

### AUBO driver and ros2_control

启用 `enable_aubo_driver:=true` 后，AUBO driver、controller manager、joint trajectory controller、joint state broadcaster 等标准 ROS2 组件会引入更多 topic/service。本文不展开 ros2_control 自动生成的完整接口，调试时以运行时命令为准：

```bash
ros2 topic list
ros2 service list
ros2 control list_controllers
```

## 7. Launch Arguments and Interface Mapping

以下映射基于 `ros2_ws/src/vision_coordinate_bringup/launch/system.launch.py`。

| Launch argument | Default | Interface impact |
| --- | --- | --- |
| `enable_yolo` | `true` | 启动 `yolo_vision_node`，发布 `/vision/detections`。 |
| `topic_name` | `/vision/detections` | 作为 YOLO 输出 topic，同时作为坐标转换节点输入 topic。 |
| `enable_v2b` | `true` | 启动 `vision_to_base_node`，订阅 `topic_name`，发布 `/vision/targets_base`。 |
| `enable_decision` | `true` | 启动 `sorting_decision_node`，订阅 `/vision/targets_base`，发布 `/sorting/state`，提供 `/sorting/start_once`、`/sorting/start_loop`、`/sorting/stop`。 |
| `enable_arm` | `true` | 启动 `aubo_arm_executor_node`，提供 `/arm/move_above`、`/arm/move_tcp_pose`、`/arm/stop`。 |
| `arm_mode` | `dry` | 控制机械臂执行层行为：`dry` 不调用 SDK，`sim`/`real` 调用 SDK。 |
| `enable_gripper` | `true` | 启动 `aubo_gripper_service_node`，提供 `/gripper/set_state`。 |
| `enable_aubo_driver` | `false` | 为 `true` 时启动 AUBO ROS2 driver；只读关节状态节点会被跳过，避免重复发布 `/joint_states`。 |
| `enable_readonly_state` | `true` | 在未启用 AUBO driver 时启动只读 `/joint_states` 和 robot state publisher 链路。 |
| `launch_rviz` | `true` | 启动 RViz。 |
| `camera_preview` | `off` | 控制 YOLO 视觉预览窗口。 |
| `config_path` | `camera/camera_config.json` | YOLO/相机配置路径。 |
| `model_path` | `yolo/model/yolo11s-seg.pt` | YOLO 模型路径。 |
| `decision_config` | `sorting_decision/config/sorting_task.yaml` | 分拣任务配置。 |
| `executor_config_path` | `aubo/control/aubo_config.json` | 机械臂执行器和夹爪服务使用的 AUBO 配置。 |
| `gripper_config_path` | `gripper_controller/config/gripper_config.yaml` | 夹爪 IO 配置。 |
| `readonly_state_publish_hz` | `10.0` | 只读 `/joint_states` 发布频率。 |

## 8. Common Runtime Checks

启动后检查节点：

```bash
ros2 node list
```

检查 topic 和类型：

```bash
ros2 topic list
ros2 topic type /vision/detections
ros2 topic type /vision/targets_base
ros2 topic type /sorting/state
ros2 topic type /joint_states
```

检查 service 和类型：

```bash
ros2 service list
ros2 service type /sorting/start_once
ros2 service type /sorting/start_loop
ros2 service type /sorting/stop
ros2 service type /arm/move_tcp_pose
ros2 service type /arm/stop
ros2 service type /gripper/set_state
```

查看关键数据：

```bash
ros2 topic echo /vision/detections --once
ros2 topic echo /vision/targets_base --once
ros2 topic echo /sorting/state --once
ros2 topic echo /joint_states --once
```

触发分拣：

```bash
ros2 service call /sorting/start_once std_srvs/srv/Trigger "{}"
ros2 service call /sorting/start_loop std_srvs/srv/Trigger "{}"
ros2 service call /sorting/stop std_srvs/srv/Trigger "{}"
```

直接测试夹爪服务：

```bash
ros2 service call /gripper/set_state sorting_interfaces/srv/SetGripper "{command: open}"
ros2 service call /gripper/set_state sorting_interfaces/srv/SetGripper "{command: close}"
ros2 service call /gripper/set_state sorting_interfaces/srv/SetGripper "{command: off}"
```

直接测试机械臂 TCP 服务：

```bash
ros2 service call /arm/move_tcp_pose sorting_interfaces/srv/MoveTcpPose \
  "{x: 0.4, y: 0.0, z: 0.3, rx: 3.14, ry: 0.0, rz: 3.14}"
```

## 9. Removed or Non-default Interfaces

以下接口不属于当前默认主链路：

| Interface | Status |
| --- | --- |
| `/sorting/grasp_plan` | 历史接口，当前源码主链路不发布。 |
| `/sorting/controller_state` | 历史接口，当前源码主链路不发布。 |
| `/sorting/plan_debug` | 历史接口，当前源码主链路不发布。 |
| `/sorting/executor_state` | 历史接口，当前源码主链路不发布。 |
| `/sorting/execution_debug` | 历史接口，当前源码主链路不发布。 |
| `/sorting_executor/start` | 历史接口，当前源码主链路不提供。 |
| `/aubo_ab_test/*` | 对应测试包未保留在当前开源结构中。 |
| `/aubo_teleop/*` | 对应遥操作包未保留在当前开源结构中。 |

## 10. Notes

1. `aubo_ros2_driver/src/aubo_hardware_interface.cpp` 中出现的 `setTopic`、`subscribe` 是 AUBO SDK/RTDE 通道，不等同于 ROS2 topic。
2. `system.launch.py` 会根据 enable 参数决定是否启动节点；本文的“默认”以当前 launch 默认值为准。
3. 如果手动启动单个节点或第三方组件，实际 topic/service 以 `ros2 topic list` 和 `ros2 service list` 为准。
