# openarmx_teleop_vr — Technical Reference

[中文技术详解](REFERENCE_CN.md) | [Suite Overview (EN)](README.md) | [套件简介 (CN)](README_CN.md)

**Version**: `V6.1`

This document is the unified technical reference for both ROS 2 packages in `openarmx_teleop_vr`:
1. [`openarmx_teleop_bridge_vr`](#1-openarmx_teleop_bridge_vr)
2. [`openarmx_cartesian_vr_adapter`](#2-openarmx_cartesian_vr_adapter)

---

## 1. `openarmx_teleop_bridge_vr`

### 1.1 Architecture & UDP Ingestion

- **Metadata**: Version `V6.1`, `openarmx_teleop_bridge_vr`, `ament_cmake` (C++), license `CC-BY-NC-SA-4.0`.
- **Executable / Node**: `openarmx_teleop_bridge_vr_node` (`PoseBridgeNode`).
- **Receiver Thread**: Dedicated `std::thread receiver_thread_` running blocking IPv4 `SOCK_DGRAM` `recvfrom()` with a `1 s` `SO_RCVTIMEO` timeout (`kMaxDatagramSize = 512` bytes). Performs zero coordinate transforms, scaling, or IK.

### 1.2 Supported UDP Text Wire Protocol (Whitespace-Delimited)

| Message Type | Wire Format | Notes |
| --- | --- | --- |
| Relative Hand | `LEFT\|L\|RIGHT\|R <x> <y> <z> <qx> <qy> <qz> <qw> [trigger] [grip] [btn_a] [btn_b] [btn_x] [btn_y] [rate(0.1\|1.0)] [timestamp_ns]` | If the rate token is neither `0.1` nor `1.0`, it is parsed via `std::stoll` as `timestamp_ns` and `rate` defaults to `0.1` |
| Absolute Hand | `LEFT_ABS\|RIGHT_ABS <same hand payload>` | Publishes under `vr/{left,right}/*` |
| Head Pose | `HEAD <x> <y> <z> <qx> <qy> <qz> <qw> [timestamp_ns]` | Publishes `vr/head/pose` |
| Joystick Axes | `JOY LEFT\|RIGHT <jx> <jy> [timestamp_ns]` | Publishes 2-element `Float32MultiArray` |
| Joystick Click | `BTN LEFT\|RIGHT JOYSTICK <0\|1> <timestamp_ns>` | Only `JOYSTICK` is accepted |
| Pose Source Config | `CFG POSE_MODE <0\|1> <timestamp_ns>` | `0 -> "gripper"`, `1 -> "hand"` |
| Control Mode | `MODE <string> [timestamp_ns]` | Publishes `vr/control_mode` |
| Calibration Done | `CALIBRATE_DONE [timestamp_ns]` | Publishes `vr/calibrate_done` |

### 1.3 Input Validation & Clock Monotonicity Gate (`acceptPoseClock`)

Applied independently to all 5 pose streams (`0`=left rel, `1`=right rel, `2`=left abs, `3`=right abs, `4`=head):
1. Rejects negative `timestamp_ns`, any non-finite coordinate, or quaternion `norm^2 <= 1e-12`.
2. Enforces **strictly increasing** positive `timestamp_ns` per stream (duplicates and out-of-order datagrams are dropped prior to publishing pose, trigger, grip, or buttons). `timestamp_ns == 0` is permitted for legacy unstamped senders.
3. **Auto-Reset on Silence (`stamp_mode == "receive"`)**: If a non-monotonic/reset timestamp arrives after `> 2.0 s` of silence on that stream, the monotonicity baseline resets (`last_source_ns_[stream] = 0`) and accepts the new stream. If silence is `<= 2.0 s`, the packet is rejected.
4. **`stamp_mode == "source_ros"`**: Requires `timestamp_ns > 0` and `-0.02 s <= (receive_ros_ns - timestamp_ns) <= source_max_age_s` (default `0.25 s`).
5. **Clock Diagnostic Topic**: Publishes `vr/packet_clock` (`std_msgs/msg/Int64MultiArray`, QoS depth `1`): `[1, stream, raw_source_ns, receive_ros_ns, accepted(0|1), cumulative_rejections]`.

### 1.4 Published Topics & Parameters (All Relative / Startup-Only)

| Topic | Type | QoS | Source Stream |
| --- | --- | --- | --- |
| `pico_{left,right}_controller/pose` | `geometry_msgs/msg/PoseStamped` | Depth `1` | Relative hand (`frame_id = "pico_hmd"`) |
| `pico_{left,right}_controller/{trigger,grip,rate}` | `std_msgs/msg/Float32` | Depth `10` | Relative hand (note: `rate` publishes to both sides on each hand packet) |
| `pico_right_controller/button_{a,b}` / `pico_left_controller/button_{x,y}` | `std_msgs/msg/Bool` | Depth `10` | Relative hand face buttons |
| `pico_{left,right}_controller/joystick` / `button_joystick` | `Float32MultiArray` / `Bool` | Depth `10` | `JOY` / `BTN ... JOYSTICK` |
| `vr/{left,right}/pose_absolute`, `vr/head/pose` | `geometry_msgs/msg/PoseStamped` | Depth `1` | Absolute hand & HMD |
| `vr/{left,right}/{trigger,grip}`, `vr/rate` | `std_msgs/msg/Float32` | Depth `10` | Absolute hand |
| `vr/right/button_{a,b}`, `vr/left/button_{x,y}` | `std_msgs/msg/Bool` | Depth `10` | Absolute hand |
| `vr/controller_pose_mode`, `vr/control_mode`, `vr/calibrate_done` | `String` / `String` / `Bool` | Depth `10` | `CFG` / `MODE` / `CALIBRATE_DONE` |
| `vr/packet_clock` | `std_msgs/msg/Int64MultiArray` | Depth `1` | Per-packet clock validation telemetry |

**Startup Parameters** (no dynamic reconfigure): `listen_address` (`"0.0.0.0"`), `listen_port` (`5100`), `frame_id` (`"pico_hmd"`), `stamp_mode` (`"receive"` | `"source_ros"`, read-only), `source_max_age_s` (`0.25`, read-only), `publish_tf` (`false`; broadcasts `frame_id -> pico_{left,right}_controller`), plus 28 topic/frame override parameters.

---

## 2. `openarmx_cartesian_vr_adapter`

Package metadata: `openarmx_cartesian_vr_adapter`, `ament_cmake` (C++17, Eigen3), license `CC-BY-NC-SA-4.0`. Builds two zero-IK executables.

### 2.1 Primary Node: `vr_cartesian_rt_mapper` (`launch/vr_cartesian_rt_mapper.launch.py`)

Designed for the 250 Hz in-process `openarmx_cartesian_controller` (works in both `execution:=unified` via `openarmx_controller_mux` and `execution:=cartesian_rt`). Uses **no IK and no TF lookup**.

#### Control Loop & State Machine (`tick()` at `control_rate`, default `250 Hz`, clamped `[10, 500] Hz`)

1. **Independent Gripper Relay**: Whenever `gripper_enable == true` and `now - trigger_arrival <= input_timeout_s`, publishes `gripper_open_m + trigger * (gripper_close_m - gripper_open_m)` to `{side}_{gripper_topic_suffix}` (decoupled from Grip clutch).
2. **Freshness & Clutch Gate**: Requires `vr_pose` valid & age `<= input_timeout_s` (`0.20 s`) AND `grip` age `<= input_timeout_s` & `grip >= grip_threshold` (`0.5`). Otherwise resets `engaged_[side] = false` and `jump_latched_[side] = false` and stops publishing `target_pose` (allowing the RT controller to hold smoothly).
3. **Session Anchoring**: On rising edge of Grip, waits for `current_pose` freshness (`<= 0.5 s`), captures `robot_anchor = current_pose`, `vr_anchor = vr_pose`, `prev_vr_pose = vr_pose`, `session_start_time = now`, and immediately publishes `robot_anchor`.
4. **VR Jump Guard (`vr_jump_guard_enable = true`)**: On every new VR sequence number, computes displacement `dp` and geodesic rotation `drot` between `prev_vr_pose` and `vr_pose`. If `!isfinite(dp) || !isfinite(drot) || dp > max_vr_jump_pos_m (0.12 m) || drot > max_vr_jump_rot_rad (0.60 rad)`, latches `jump_latched_[side] = true` and halts `target_pose` output until Grip is released and re-pressed.
5. **Relative Mapping & Soft-Start Blend**:
   - Blend factor: $\alpha = \mathrm{clamp}\!\left(\frac{t - t_{\text{start}}}{T_{\text{soft}}}, 0, 1\right)$ (default $T_{\text{soft}} = 0.30\,\text{s}$).
   - Relative VR delta: $\Delta = T_{\text{vr,anchor}}^{-1}\,T_{\text{vr}}$.
   - Translation: $p_{\text{target}} = p_{\text{robot,anchor}} + \alpha\,R_{\text{robot,anchor}}\,A_{\text{side}}\,(\text{scale} \odot \Delta_p)$.
   - Rotation: $R_{\Delta,\text{robot}} = M_{\text{side}}\,\Delta_R\,M_{\text{side}}^T$, $R_{\text{target}} = R_{\text{robot,anchor}}\,\mathrm{slerp}(I, R_{\Delta,\text{robot}}, \alpha)$.
6. **Cadence-Preserving Publication**: Publishes `target_pose` only on (a) a new VR sample, (b) while `blend < 1`, or (c) a `25 Hz` (`>= 0.04 s`) stationary heartbeat, preventing zero-order hold from distorting downstream velocity feedforward differentiation.

#### ROS 2 Interfaces (`vr_cartesian_rt_mapper`)

| Direction | Topic | Type | QoS |
| --- | --- | --- | --- |
| Sub | `pico_{left,right}_controller/pose` | `geometry_msgs/msg/PoseStamped` | `SensorDataQoS` (BestEffort) |
| Sub | `pico_{left,right}_controller/{grip,trigger}` | `std_msgs/msg/Float32` | Depth `10` |
| Sub | `{left,right}_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | Depth `10` |
| Pub | `{left,right}_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, `BestEffort`, `Volatile` |
| Pub | `{left,right}_{gripper_topic_suffix}` | `std_msgs/msg/Float64MultiArray` | Depth `1` (1-element vector `[opening_m]`) |

#### Complete Parameter Table (`vr_cartesian_rt_mapper`, Startup-Only)

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `arm_selection` | `string` | `"both"` | `"both"`, `"left"`, or `"right"` |
| `base_frame` | `string` | `"openarmx_body_link0"` | Fallback `frame_id` if `current_pose` frame is empty |
| `control_rate` | `double` | `250.0` (`Hz`) | Internal timer rate (clamped `[10, 500]`) |
| `input_timeout_s` | `double` | `0.20` (`s`) | VR pose/grip/trigger freshness timeout |
| `grip_threshold` | `double` | `0.5` | Clutch engagement threshold (`[0, 1]`) |
| `soft_start_s` | `double` | `0.30` (`s`) | Soft-start ramp duration |
| `vr_jump_guard_enable` | `bool` | `true` | Enable anti-occlusion/teleport jump latch |
| `max_vr_jump_pos_m` | `double` | `0.12` (`m`) | Maximum single-frame position delta |
| `max_vr_jump_rot_rad` | `double` | `0.60` (`rad`) | Maximum single-frame rotation delta |
| `gripper_enable` | `bool` | `true` | Enable Trigger-to-gripper relay |
| `gripper_open_m` / `gripper_close_m` | `double` | `0.0` / `0.04` (`m`) | Linear Trigger mapping endpoints |
| `gripper_topic_suffix` | `string` | `"gripper_controller/commands"` | Appended to `{side}_` |
| `position_scale_xyz` | `double[3]` | `[1.0, 1.0, 1.0]` | Positive finite XYZ scale vector |
| `{left,right}_axis_matrix` | `double[9]` | `I3` | Proper `SO(3)` translation axis alignment matrix |
| `{left,right}_orientation_matrix` | `double[9]` | `I3` | Proper `SO(3)` rotation axis alignment matrix |

### 2.2 Alternative Node: `cartesian_vr_adapter` (`launch/cartesian_vr_adapter.launch.py`)

Targets `openarmx_cartesian_trajectory_controller` (KDL-based CSP trajectory controller; launched together via `openarmx_bringup/launch/openarmx.cartesian_vr.launch.py`):
- Anchors via TF `base_frame -> openarmx_{left,right}_link7_pico` (`50 ms` lookup timeout).
- Publishes single-point `trajectory_msgs/msg/MultiDOFJointTrajectory` (`time_from_start = trajectory_duration_s = 0.04 s`) to `{side}_joint_trajectory_controller/cartesian_reference` at `control_rate` (`250 Hz`) while Grip is held.
- Publishes `{trigger * 0.04}` to `{side}_gripper_controller/commands` only while Grip is held and fresh.
- Defaults: `position_scale_xyz = [1.0, 1.0, 0.9]`, `input_timeout_s = 0.10 s`. Does not include soft-start blending, jump guard, or cadence gating.

## 3. Operational Notes

- **Startup-Only Parameters**: Neither `openarmx_teleop_bridge_vr_node` nor `vr_cartesian_rt_mapper` registers dynamic parameter callbacks; restart the node after changing parameters.
- **O6 Hands / Bare Flange**: Set `gripper_enable:=false` on `vr_cartesian_rt_mapper` when grippers are not installed.
- **`openarmx_ik_control_panel` Override**: Current zero-IK VR mappers are gated exclusively by the physical Grip clutch and do not subscribe to `openarmx_teleop_vr/ik_enable_override`.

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
