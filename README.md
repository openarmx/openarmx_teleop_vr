# openarmx_teleop_vr

[中文版](README_CN.md) | [Technical Reference (EN)](REFERENCE.md) | [技术详解 (CN)](REFERENCE_CN.md)

**Version**: `V6.1`

## Package Suite Overview

`openarmx_teleop_vr` is the VR teleoperation frontend suite for the **OpenArmX V6.1** bimanual manipulator platform. It contains two modular C++ ROS 2 packages that bridge Pico VR headset/controller UDP streams into safe, robot-base-frame Cartesian targets and gripper commands:

| Package | Executable(s) | Role |
| --- | --- | --- |
| `openarmx_teleop_bridge_vr` | `openarmx_teleop_bridge_vr_node` | Pure UDP-to-ROS 2 bridge (port `5100`) parsing Pico VR datagrams with clock monotonicity and validity filtering |
| `openarmx_cartesian_vr_adapter` | `vr_cartesian_rt_mapper` (primary), `cartesian_vr_adapter` (CSP trajectory) | Zero-IK pose translation & safety relay: Grip clutch, anchor relative mapping, soft-start blending, VR jump guard, and Trigger gripper relay |

> **Architecture Note**: This suite performs **no inverse kinematics (IK)** and publishes **no velocity commands**. It translates raw VR controller poses into safe robot-base-frame TCP targets (`target_pose` or `cartesian_reference`); all 250 Hz inverse kinematics, velocity feedforward estimation, and actuator control execute in-process inside `openarmx_ros2/openarmx_controller`.

## Demo

**VR Bimanual Teleoperation**

<img src="./assets/openarmx_teleop_vr.gif" alt="OpenArmX VR teleoperation demo" width="360" />

**Gripper / Dexterous Control**

<img src="./assets/openarmx_hand.gif" alt="OpenArmX VR gripper demo" width="360" />

## End-to-End Signal Flow

```text
Pico VR Headset / APK (UDP port 5100, ~72–90 Hz)
  │
  ▼  openarmx_teleop_bridge_vr_node
  │  /pico_{left,right}_controller/{pose, grip, trigger, ...}
  ▼  vr_cartesian_rt_mapper  ◄── /{left,right}_cartesian_controller/current_pose
  │  (Grip clutch · anchor · 0.30s soft-start · jump guard · native cadence)
  ├──► /{left,right}_cartesian_controller/target_pose  ──► openarmx_cartesian_controller (250 Hz IK + RNEA)
  └──► /{left,right}_gripper_controller/commands       ──► decoupled J8 gripper controller
```

## Key Capabilities

- **Reliable UDP Ingestion (`openarmx_teleop_bridge_vr`)**: Parses relative/absolute hand poses, head pose, joystick axes/clicks, and mode/calibration messages over IPv4 UDP while filtering NaN values, invalid quaternions, and out-of-order timestamps.
- **Grip Clutch & Anchor Relative Mapping (`vr_cartesian_rt_mapper`)**: Arm targets are published only while Grip is held (`>= 0.5`), anchoring at the live `current_pose` on engagement so the manipulator follows relative hand motion without abrupt jumps.
- **Soft-Start & Anti-Teleport Jump Guard**: Applies a `0.30 s` linear/SLERP ramp on every Grip engagement and latches to a safe hold if single-frame VR displacement exceeds `0.12 m` or `0.60 rad` (cleared by releasing and re-pressing Grip).
- **Cadence-Preserving Streaming**: Publishes `target_pose` on each new VR sample (plus soft-start ramp and 25 Hz stationary heartbeat) so downstream velocity feedforward differentiation remains clean.
- **Decoupled Gripper Trigger Relay**: Maps Trigger (`0.0–1.0`) linearly to `0.0–0.04 m` on `{left,right}_gripper_controller/commands` independently of Grip clutch (set `gripper_enable:=false` when using O6 hands or bare flanges).

## Quick Start

### 1. Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  openarmx_teleop_bridge_vr \
  openarmx_cartesian_vr_adapter \
  --parallel-workers 2
source install/setup.bash
```

### 2. Launch Control Stack (Terminal 1)

Start OpenArmX in `unified` (4-in-1) or `cartesian_rt` mode (example using fake hardware):

```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified launch_rviz:=true
```

### 3. Launch VR Bridge & RT Mapper (Terminals 2 & 3)

```bash
# Terminal 2: UDP receiver (port 5100)
ros2 run openarmx_teleop_bridge_vr openarmx_teleop_bridge_vr_node \
  --ros-args -p listen_port:=5100

# Terminal 3: Zero-IK RT Cartesian mapper
ros2 launch openarmx_cartesian_vr_adapter vr_cartesian_rt_mapper.launch.py \
  arm_selection:=both
```

*(Alternatively, `openarmx_manager` launches both `openarmx_teleop_bridge_vr_node` and `vr_cartesian_rt_mapper` automatically from the VR Receiver page.)*

### 4. Alternative CSP Trajectory Pipeline

When using KDL CSP Cartesian trajectory control (`openarmx_cartesian_trajectory_controller`):

```bash
ros2 launch openarmx_bringup openarmx.cartesian_vr.launch.py
```

## Key Parameters Summary

| Node | Parameter | Default | Description |
| --- | --- | --- | --- |
| `openarmx_teleop_bridge_vr_node` | `listen_address` / `listen_port` | `"0.0.0.0"` / `5100` | UDP bind address and port |
| `openarmx_teleop_bridge_vr_node` | `stamp_mode` | `"receive"` | `"receive"` (host ROS time, auto-resets after `> 2.0 s` silence) or `"source_ros"` |
| `vr_cartesian_rt_mapper` | `arm_selection` | `"both"` | `"both"`, `"left"`, or `"right"` |
| `vr_cartesian_rt_mapper` | `grip_threshold` / `input_timeout_s` | `0.5` / `0.20 s` | Clutch threshold and VR input freshness timeout |
| `vr_cartesian_rt_mapper` | `soft_start_s` | `0.30 s` | Engagement ramp duration |
| `vr_cartesian_rt_mapper` | `max_vr_jump_pos_m` / `max_vr_jump_rot_rad` | `0.12 m` / `0.60 rad` | Single-frame teleport jump guard thresholds |
| `vr_cartesian_rt_mapper` | `gripper_enable` / `gripper_open_m` / `gripper_close_m` | `true` / `0.0` / `0.04` | Trigger-to-gripper range (`m`) |
| `vr_cartesian_rt_mapper` | `position_scale_xyz` | `[1.0, 1.0, 1.0]` | Per-axis relative translation scale |

For the complete UDP wire protocol, clock-gating state machine, pose transformation equations, full topic/parameter tables, and operational notes, see [REFERENCE.md](REFERENCE.md).

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Information |
|---------|-------------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Documentation | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact | Mr. Wang |
