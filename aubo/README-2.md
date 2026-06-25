# aubo_ros2_driver

遨博机器人ROS2驱动

## 在 rviz 中查看 aubo 机器人模型（以 aubo_i5 为例）

```bash
ros2 launch aubo_description aubo_viewer.launch.py
```

## 驱动真实机械臂前建议优先完成 URDF 校准

建议先根据机器人当前控制器返回的校准补偿生成校准版 URDF，再进行实机驱动、MoveIt 规划和轨迹验证。

如果直接使用未校准的默认 URDF，可能存在以下风险：

- 规划模型与真实机器人运动学参数不一致，末端位姿存在偏差。
- RViz、MoveIt 中显示的姿态和实机反馈不完全一致，影响问题定位。
- TCP 验证、轨迹复现、离线点位比对等依赖模型精度的功能，结果可能不可靠。

推荐方法：

```bash
cd /root/Desktop/aubo_ros2_ws
python3 src/aubo_description/scripts/calibrate_urdf_dh.py \
  --robot-model aubo_i5 \
  --robot-ip 192.168.127.128
colcon build --packages-select aubo_description
```

说明：

- 生成结果默认写入 `src/aubo_description/urdf/<robot_model>_calibrated.urdf`。
- `--robot-ip` 需要显式传入。
- 运行前请确认当前 Python 环境可以导入 `numpy` 和 `pyaubo_sdk`。
- 生成后需要单独重新编译 `aubo_description` 包。

## 驱动真实机械臂 aubo_i10H（修改机器人对应 `robot_ip`、`aubo_type`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_control.launch.py aubo_type:=aubo_i10H robot_ip:=192.168.31.200 \
  use_fake_hardware:=false
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i10H
```

## 驱动真实机械臂 aubo_i10H 单点轨迹执行 demo（修改机器人对应 `robot_ip`、`aubo_type`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_control.launch.py aubo_type:=aubo_i10H robot_ip:=192.168.31.200 \
  use_fake_hardware:=false
ros2 launch ros_joints_plan joints_plan.launch.py aubo_type:=aubo_i10H
```

## 服务节点驱动真实机械臂（修改机器人对应 `robot_ip`）

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_client.launch.py robot_ip:=127.0.0.1 log_level:=info
```

## 调用示例

```bash
source install/setup.bash
ros2 service call /jsonrpc_service aubo_msgs/srv/JsonRpc \
"{cls: 'RobotState', func: 'getTcpPose', params: '[]'}"
```

## 响应示例

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotState', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', error='None')
```

## 异常响应示例（输入错误类 `RobotStat`）

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotStat', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='None', error='{"code": -32601, "message": "method not found: rob1.RobotStat.getTcpPose"}')
```

## aubo_sdk 接口参考文档

[aubo_sdk developer](https://docs.aubo-robotics.cn/arcs_api/index.html)
器人系列代码><机器人负载><机器人系列扩展代码>)之后，通过减号连接，字符和数字的组合，可选

i20-1650: 1650指代臂展(非常不建议)



## 内部用模型文件及.conf文件命名规范

```
<品牌简称小写>_<机器人系列代码><机器人负载>_<机器人SN码中对应的版本>

aubo_i5_10 # i5标准版
aubo_i5_11 # i5标准版末端360
aubo_i5_12 # i5标准版加长版
aubo_i5_13 # i5标准版加长版末端360
```

### 1. 现行SN码简介

| 型号 | 型号说明 | 版本 |                        版本说明                        | 改动号 |         改动说明         |
| :--: | :------: | :--: | :----------------------------------------------------: | :----: | :----------------------: |
|  03  |    i3    |  10  |                  标准版：ID1-6 ±175°                   |   A    |          标准版          |
|  05  |    i5    |  11  |         标准版末端360：ID1-5 ±175°  ID6 ±360°          |   B    |      标准版末端360       |
|  07  |    i7    |  12  |               标准版加长版：ID1-6 ±175°                |   C    |       标准版加长版       |
|  10  |   i10    |  13  |      标准版加长版末端360：ID1-5 ±175°  ID6 ±360°       |   D    |   标准版加长版末端360    |
|  11  |   i12(i10B)   |  14  |               普通高速版本：ID1-6 ±175°                |   E    |        高速瑞声版        |
|  16  |   i16    |  15  |                高速瑞声版：ID1-6 ±175°                 |   F    |        高速标准版        |
|  20  |   i20    |  16  |      普通高速末端360版本：ID1-5 ±175°  ID6 ±360°       |   G    |    高速标准版末端360     |
|  13  |    C3    |  17  |                高速标准版：ID1-6 ±175°                 |   H    |      高速小减速比版      |
|  15  |    C5    |  18  |       高速标准版末端360：ID1-5 ±175°  ID6 ±360°        |   I    |  高速小减速比版末端360   |
|  17  |   C10    |  19  |              高速小减速比版：ID1-6 ±175°               |   J    |   标准版配六维力传感器   |
|  18  |   C16    |  20  |     高速小减速比版末端360：ID1-5 ±175°  ID6 ±360°      |   K    |       标准版配视觉       |
|  19  |   C20    |  21  |           标准版配六维力传感器：ID1-6 ±175°            |   L    | 高速标准版配六维力传感器 |
|  23  |    E3    |  22  |               标准版配视觉：ID1-6 ±175°                |   M    |     高速标准版配视觉     |
|  24  |   i30    |  23  |         高速标准版配六维力传感器：ID1-6 ±175°          |   N    |     高速标准版加长版     |
|  25  |    E5    |  24  |             高速标准版配视觉：ID1-6 ±175°              |   O    | 高速标准版加长版末端360  |
|  21  |   E10    |  25  |             高速标准版加长版：ID1-6 ±175°              |   P    |   高速末端360/ID1 360    |
|  26  |   E16    |  26  |    高速标准版加长版末端360：ID1-5 ±175°  ID6 ±360°     |   Q    |        特殊定制版        |
|  22  |   E20    |  27  | 高速末端360/ID1 360：ID1 ±360°  ID2-5 ±175°  ID6 ±360° |   R    |    标准版（标配360）     |
|  33  |    G3    |  28  |          标准版ID1 360：ID1 ±360°  ID2-6±175°          |   S    |  高速标准版（标配360）   |
|  34  |    G6    |  29  |                特殊定制版：ID1-6 ±175°                 |   T    |  标准加长版（标配360）   |
|  35  |    i3H   |  30  |             标准版（标配360）：ID1-6 ±360°             |    U    |  配一维力控传感器       |
|  36  |    i5H   |  31  |           高速标准版（标配360）：ID1-6 ±360°           |   V   |          关节限位         |
|  37  |    i7H   |  32  |           标准加长版（标配360）：ID1-6 ±360°           |   W    |        i5改i7         |
|  38  |    i10H  |  33  |         高速标准加长版（标配360）：ID1-6 ±360°         |        |                          |
|  39  |    i12H  |  34  |      标准版配六维力传感器（标配360）：ID1-6 ±360°      |        |                          |
|  40  |    i16H  |  35  |           高速瑞声版（标配360）：ID1-6 ±360°           |        |                          |
|  41  |    T12   |  36  |           柏惠维康版（标配360）：ID1-6 ±360°           |        |                          |
|  42  |    T6   |  37  |   标准版配一维力传感器（外走线标配360）：ID1-6 ±360°   |        |                          |
|      |          |  38  |   标准版配一维力传感器（内走线标配360）：ID1-6 ±360°   |        |                          |
|      |          |  39  |   标准版（CANLite协议）：ID1-6 ±360°                 |        |                          |


### 2. 已支持的机器人型号

| 机器人型号  | 是否量产 |                      备注                      |
| :---------: | :------: | :--------------------------------------------: |
|   aubo_i3   |          |             保留型号，兼容之前版本             |
| aubo_i3_10  |    ×     |           量产版本已变更，现为老版本           |
| aubo_i3_30  |    √     |                  实际量产版本                  |
| aubo_i3_31  |    √     |                    如影定制                    |
| aubo_i3_37  |    √     |                 力控一维外走线                 |
| aubo_i3_38  |    √     |                 力控一维内走线                 |
|   aubo_S3   |    ×     |                  低成本机械臂                  |
|   aubo_i5   |          |             保留型号，兼容之前版本             |
| aubo_i5_10  |    ×     |           量产版本已变更，现为老版本           |
| aubo_i5_11  |    ×     |      末端360。量产版本已变更，现为老版本       |
| aubo_i5_30  |    √     | 标准版本，目前发往海外主要量产版本。近期会变更 |
| aubo_i5_31  |    √     |                实际量产出货版本                |
| aubo_i5_36  |    √     |                   柏惠维康版                   |
| aubo_i5_37  |    √     |                 力控一维外走线                 |
| aubo_i5_38  |    √     |                 力控一维内走线                 |
|  aubo_i5L   |          |              留型号，兼容之前版本              |
| aubo_i5_12  |    ×     |           量产版本已变更，现为老版本           |
| aubo_i5_13  |    ×     |      末端360。量产版本已变更，现为老版本       |
| aubo_i5_32  |    √     |                  实际量产版本                  |
| aubo_i5_33  |    ×     |                 高速标准加长版                 |
| aubo_i5F_34 |    √     |                   力控定制版                   |
|  aubo_iS5   |    x     |                  高性能机械臂                  |
|   aubo_i7   |          |             保留型号，兼容之前版本             |
| aubo_i7_10  |    ×     |           量产版本已变更，现为老版本           |
| aubo_i7_11  |    ×     |      末端360。量产版本已变更，现为老版本       |
| aubo_i7_30  |    √     |                  实际量产版本                  |
|  aubo_iS7   |    x     |                  高性能机械臂                  |
|  aubo_i10   |          |             保留型号，兼容之前版本             |
| aubo_i10_10 |    ×     |           量产版本已变更，现为老版本           |
| aubo_i10_11 |    ×     |      末端360。量产版本已变更，现为老版本       |
| aubo_i10_30 |    √     |                  实际量产版本                  |
|  aubo_i12   |          |             保留型号，兼容之前版本             |
| aubo_i12_30 |    √     |                  实际量产版本                  |
|  aubo_i16   |          |             保留型号，兼容之前版本             |
| aubo_i16_30 |    √     |                  实际量产版本                  |
|  aubo_i20   |          |             保留型号，兼容之前版本             |
| aubo_i20_30 |    √     |            实际量产版本，即原本i10B            |
| aubo_c3_30  |    √     |                    铂睿谐波                    |
| aubo_c5_30  |    √     |               铂睿谐波+自研电机                |
| aubo_e3_10  |    √     |                    铂睿谐波                    |
| aubo_e5_10  |    √     |               铂睿谐波+自研电机                |
| aubo_e10_10 |    √     |                    自研电机                    |
| aubo_i5h_30 |    √     |               自研电机+三编码器                |



## 如何导入一个新的机器人型号

参考 [CONTRIBUTING.md](CONTRIBUTING.md)

## 生成校准版 URDF

可以使用 `scripts/calibrate_urdf_dh.py` 读取机器人 RPC 返回的 DH 校准补偿，并生成新的校准版 URDF 文件。
脚本启动时会先检查运行依赖；当前至少需要 `numpy` 和可导入的 `pyaubo_sdk`。

```bash
python3 scripts/calibrate_urdf_dh.py \
  --robot-model aubo_i10H \
  --robot-ip 192.168.15.128 \
  --temperature 20
```

也可以直接把 `--urdf-in` 写成机器人名称，脚本会自动到 `urdf/` 目录下查找对应文件：

```bash
python3 scripts/calibrate_urdf_dh.py \
  --urdf-in aubo_i10H \
  --robot-ip 192.168.15.128 \
  --temperature 20
```

默认输出路径为 `urdf/<robot_model>_calibrated.urdf`，会直接和其他 `.urdf` 文件放在一起。脚本不会覆盖输入 URDF；若目标文件已存在，需要显式传入 `--force`。

生成新的校准版 URDF 后，需要重新执行 `colcon build --packages-select aubo_description`，使新文件被正确安装到工作空间。

# 在 gazebo 中仿真 aubo 机器人（以 aubo_i5 为例）

roslaunch aubo_gazebo aubo_bringup.launch robot_model:=aubo_i5

roslaunch aubo_i5_moveit_config moveit_planning_execution.launch sim:=true

roslaunch aubo_i5_moveit_config moveit_rviz.launch










​	
