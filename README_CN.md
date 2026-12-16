# openarmx_teleop_vr

[English](README.md) | [技术详解 (CN)](REFERENCE_CN.md) | [Technical Reference (EN)](REFERENCE.md)

**版本**：`V6.1`

## 功能包套件简介

`openarmx_teleop_vr` 是面向 **OpenArmX V6.1** 双臂机械臂平台的 VR 遥操作前端套件，包含 2 个独立的 C++ ROS 2 功能包，负责将 Pico VR 头显/手柄的 UDP 数据流安全接入并转换为机械臂基坐标系下的笛卡尔目标位姿与夹爪控制指令：

| 功能包 | 可执行节点 | 职责定位 |
| --- | --- | --- |
| `openarmx_teleop_bridge_vr` | `openarmx_teleop_bridge_vr_node` | 纯 UDP 到 ROS 2 桥接节点（端口 `5100`），解析 Pico VR 文本协议并执行时钟单调性与数据有效性过滤 |
| `openarmx_cartesian_vr_adapter` | `vr_cartesian_rt_mapper`（主力）、`cartesian_vr_adapter`（CSP 轨迹备选） | 零逆解位姿中转与安全适配节点：负责 Grip 离合、相对位姿锚定、软启动、防跳变锁存与 Trigger 夹爪映射 |

> **架构说明**：本套件**不包含逆运动学（IK）求解器，也不向外计算或发布速度指令**。它仅负责将 VR 原始位姿安全转换为机械臂基坐标系下的 TCP 目标位姿（`target_pose` 或 `cartesian_reference`）；250 Hz 实时逆运动学、速度前馈估算与电机驱动均在 `openarmx_ros2/openarmx_controller` 内部完成。

## 效果演示

**VR 双臂遥操作演示**

<img src="./assets/openarmx_teleop_vr.gif" alt="OpenArmX VR 双臂遥操作演示" width="360" />

**夹爪 / 末端控制演示**

<img src="./assets/openarmx_hand.gif" alt="OpenArmX VR 夹爪控制演示" width="360" />

## 端到端数据链路

```text
Pico VR 头显 / APK（UDP 5100 端口，约 72–90 Hz）
  │
  ▼  openarmx_teleop_bridge_vr_node（纯解包过滤，零坐标变换）
  │  /pico_{left,right}_controller/{pose, grip, trigger, ...}
  ▼  vr_cartesian_rt_mapper  ◄── /{left,right}_cartesian_controller/current_pose
  │  （Grip 离合 · 位姿锚定 · 0.30s 软启动 · 防遮挡跳变 · 原生节拍发送）
  ├──► /{left,right}_cartesian_controller/target_pose  ──► openarmx_cartesian_controller（250 Hz 逆解 + RNEA）
  └──► /{left,right}_gripper_controller/commands       ──► 解耦 J8 夹爪控制器
```

## 核心特性

- **高可靠 UDP 接入（`openarmx_teleop_bridge_vr`）**：解析相对/绝对手部位姿、头显位姿、摇杆轴/按键、模式与标定消息，自动拦截 `NaN`、零四元数及乱序重复数据包。
- **Grip 离合与相对锚定（`vr_cartesian_rt_mapper`）**：仅在按住侧键 Grip（`>= 0.5`）时发布目标位姿；按下瞬间以机械臂实时 `current_pose` 为锚点叠加手柄相对位移与旋转，避免接管冲击。
- **软启动与防遮挡瞬移保护**：每次闭合 Grip 触发 `0.30 s` 线性/SLERP 软启动；单帧手柄位移超过 `0.12 m` 或旋转超过 `0.60 rad` 时立即锁存停发，松开并重新按住 Grip 后恢复。
- **保留原生 VR 节拍发布**：仅在收到新 VR 样本、软启动阶段或静止 25 Hz 心跳时发布 `target_pose`，确保下游控制器对目标位姿做微分求取速度前馈时无零阶保持失真。
- **独立夹爪扳机直通**：将扳机 `trigger`（`0.0–1.0`）线性映射为 `0.0–0.04 m` 发往 `{left,right}_gripper_controller/commands`，不受 Grip 离合门控（使用 O6 灵巧手或裸法兰时可设 `gripper_enable:=false`）。

## 快速开始

### 1. 编译

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_teleop_bridge_vr \
  openarmx_cartesian_vr_adapter \
  --parallel-workers 2
source install/setup.bash
```

### 2. 启动底层控制栈（终端 1）

以四合一（`unified`）或实时笛卡尔（`cartesian_rt`）模式启动控制栈（以仿真为例）：

```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified launch_rviz:=true
```

### 3. 启动 VR 接收桥与实时映射节点（终端 2 & 3）

```bash
# 终端 2：UDP 接收桥接（端口 5100）
ros2 run openarmx_teleop_bridge_vr openarmx_teleop_bridge_vr_node \
  --ros-args -p listen_port:=5100

# 终端 3：零逆解实时笛卡尔映射节点
ros2 launch openarmx_cartesian_vr_adapter vr_cartesian_rt_mapper.launch.py \
  arm_selection:=both
```

*（如通过 `openarmx_manager` 桌面端操作，在「VR 接收」页面点击启动即可自动联启上述两个节点。）*

### 4. 备选 CSP 笛卡尔轨迹链路

使用基于 KDL 的 CSP 笛卡尔轨迹控制器（`openarmx_cartesian_trajectory_controller`）时：

```bash
ros2 launch openarmx_bringup openarmx.cartesian_vr.launch.py
```

## 关键参数一览

| 节点 | 参数名 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `openarmx_teleop_bridge_vr_node` | `listen_address` / `listen_port` | `"0.0.0.0"` / `5100` | UDP 绑定地址与监听端口 |
| `openarmx_teleop_bridge_vr_node` | `stamp_mode` | `"receive"` | `"receive"`（宿主机 ROS 时间，静默 `> 2.0 s` 自动重置单调基线）或 `"source_ros"` |
| `vr_cartesian_rt_mapper` | `arm_selection` | `"both"` | `"both"`、`"left"` 或 `"right"` |
| `vr_cartesian_rt_mapper` | `grip_threshold` / `input_timeout_s` | `0.5` / `0.20 s` | Grip 离合阈值与 VR 输入新鲜度超时 |
| `vr_cartesian_rt_mapper` | `soft_start_s` | `0.30 s` | 离合闭合后的软启动过渡时长 |
| `vr_cartesian_rt_mapper` | `max_vr_jump_pos_m` / `max_vr_jump_rot_rad` | `0.12 m` / `0.60 rad` | 单帧防遮挡跳变保护阈值 |
| `vr_cartesian_rt_mapper` | `gripper_enable` / `gripper_open_m` / `gripper_close_m` | `true` / `0.0` / `0.04` | 扳机映射夹爪开关及行程（单位 `m`） |
| `vr_cartesian_rt_mapper` | `position_scale_xyz` | `[1.0, 1.0, 1.0]` | 三轴相对位移缩放系数 |

完整的 UDP 文本协议、时钟门控状态机、位姿映射公式、全部话题/参数清单与运行注意事项请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

---

## 📞 联系我们

### 成都长数机器人有限公司
**Chengdu Changshu Robotics Co., Ltd.**

| 联系方式 | 信息 |
|---------|------|
| 📧 邮箱 | openarmrobot@gmail.com |
| 📱 电话/微信 | +86-17746530375 |
| 🌐 官网 | https://openarmx.com/ |
| 🌐 文档 | http://docs.openarmx.com/ |
| 📍 地址 | 天津市西青区・稻潮机器人体验基地（明日之城）・天津市人形机器人中心 |
| 👤 联系人 | 王先生 |
