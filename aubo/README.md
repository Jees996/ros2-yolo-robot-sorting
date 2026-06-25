# AUBO 机械臂（Python / pyaubo_sdk）

这个目录存放 AUBO 机械臂相关的 Python 示例与控制小工具。

## 目录结构

- `aubo/example/python/`：SDK 官方/示例脚本（运动、IO、算法等）
- `aubo/control/`：本仓库自用封装与命令行工具
  - `aubo_config.json`：统一配置文件，供采姿、点动和其他工具共用
  - `capture_pose.py`：交互式采样/保存 TCP 位姿
  - `aubo_motion_client.py`：运动封装（设置防撞/低速、moveLine、仿真安全等待）
  - `jog_tcp_translate.py`：交互式 TCP 平移点动（Base 坐标系）

## 环境要求

- Python 3
- AUBO Python SDK（需保证 `import pyaubo_sdk` 可用）
- 机械臂控制器网络可达（或仿真环境）

## 快速开始

> 建议先在仿真或 `--dry-run` 下验证流程，再连真实机械臂。

### 1) 配置连接信息

编辑 `aubo/control/aubo_config.json`，至少确认：

- `robot.ip`：控制器 IP
- `robot.rpc_port`：RPC 端口（默认 30004）
- `robot.rtde_port`：RTDE 端口（默认 30010）
- `robot.username` / `robot.password`
- `motion.*`：点动和移动相关参数

关于 TCP 偏移：

- 默认 `motion.tcp_offset_mode` 应为 `preserve`
- `preserve` 表示只读取控制器/示教器当前 TCP，不自动覆盖
- 只有 `override` 才会把 `motion.tcp_offset` 写回控制器
- 如果现场 TCP 与 ROS `tool_tip_link` 语义不一致，需要单独做工具帧对齐，不建议靠把配置写成全零解决

### 2) TCP 位姿采样（保存到 output）

```bash
python3 aubo/control/capture_pose.py --config aubo/control/aubo_config.json
```

交互命令：`s` 采样保存，`d` 删除上一条，`h` 帮助，`q` 退出。

### 3) TCP 小范围平移点动（Base 坐标系）

```bash
python3 aubo/control/jog_tcp_translate.py --config aubo/control/aubo_config.json
```

按键：
- `w/s`：+Y / -Y
- `a/d`：-X / +X
- `r/f`：+Z / -Z
- `u/o`：-Roll / +Roll（绕X旋转）
- `i/k`：+Pitch / -Pitch（绕Y倾斜）
- `j/l`：-Yaw / +Yaw（绕Z旋转）
- `p`：打印实际/规划 TCP pose
- `h`：帮助
- `q`：退出

#### Dry-run（不下发运动，仅打印目标）

```bash
python3 aubo/control/jog_tcp_translate.py --config aubo/control/aubo_config.json --dry-run
```

也可以在配置里设置：`motion.dry_run: true`。

## motion 配置项（aubo_config.json）

- 防撞与速度：
  - `motion.collision_level`：碰撞灵敏度等级（示例默认 6）
  - `motion.collision_stop_type`：碰撞停止类型（示例默认 1）
  - `motion.speed_fraction`：全局速度比例（示例默认 0.2）
- 点动参数：
  - `motion.step_mm`：每次点动步长（mm）
  - `motion.max_offset_mm`：相对起始位姿的最大偏移（每轴 mm）
- TCP 参数：
  - `motion.tcp_offset_mode`：`preserve` 或 `override`
  - `motion.tcp_offset`：仅在 `override` 时生效
- moveLine 参数：
  - `motion.move_line_speed` / `motion.move_line_acc`
  - `motion.wait_timeout_sec`：等待到位超时

## 仿真说明

部分仿真环境下 `execId` 可能一直为 `-1`。`aubo_motion_client.py` 内部做了“仿真安全等待”：
- 如果短时间内未观测到运动开始，会 `assumed=True` 返回成功，避免脚本挂死。

## 安全提示

- 真实机械臂务必确保急停/限速/安全区域就绪；首次运行建议降低速度并增大安全余量。
- 点动仅做小范围平移，默认保留姿态不变；请确认 TCP/工具坐标与工装环境一致。
