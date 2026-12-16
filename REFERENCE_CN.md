# openarmx_teleop_vr — 技术详解

[English Reference](REFERENCE.md) | [套件简介 (CN)](README_CN.md) | [Suite Overview (EN)](README.md)

**版本**：`V6.1`

本文档汇总说明 `openarmx_teleop_vr` 下全部 2 个 ROS 2 功能包的协议细节、数学公式、安全状态机、完整接口与参数表：
1. [`openarmx_teleop_bridge_vr`](#1-openarmx_teleop_bridge_vr)
2. [`openarmx_cartesian_vr_adapter`](#2-openarmx_cartesian_vr_adapter)

---

## 1. `openarmx_teleop_bridge_vr`

### 1.1 架构与 UDP 接收模型

- **元信息**：版本 `V6.1`，`openarmx_teleop_bridge_vr`，`ament_cmake`（C++），许可证 `CC-BY-NC-SA-4.0`。
- **可执行节点**：`openarmx_teleop_bridge_vr_node`（类 `PoseBridgeNode`）。
- **接收线程**：独立 `std::thread receiver_thread_` 在 IPv4 `SOCK_DGRAM` 套接字上阻塞调用 `recvfrom()`（`SO_RCVTIMEO = 1 s`，单包上限 `kMaxDatagramSize = 512` 字节）。本节点不执行坐标变换、缩放或逆运动学。

### 1.2 支持的 UDP 文本协议（空格分隔）

| 报文类型 | 线缆格式 | 说明 |
| --- | --- | --- |
| 相对手部 | `LEFT\|L\|RIGHT\|R <x> <y> <z> <qx> <qy> <qz> <qw> [trigger] [grip] [btn_a] [btn_b] [btn_x] [btn_y] [rate(0.1\|1.0)] [timestamp_ns]` | 若 `rate` 字段非 `0.1` 且非 `1.0`，则经 `std::stoll` 按 64 位整数解析为 `timestamp_ns`，`rate` 默认 `0.1` |
| 绝对手部 | `LEFT_ABS\|RIGHT_ABS <同手部载荷>` | 发布至 `vr/{left,right}/*` |
| 头显位姿 | `HEAD <x> <y> <z> <qx> <qy> <qz> <qw> [timestamp_ns]` | 发布至 `vr/head/pose` |
| 摇杆轴 | `JOY LEFT\|RIGHT <jx> <jy> [timestamp_ns]` | 发布 2 元素 `Float32MultiArray` |
| 摇杆按下 | `BTN LEFT\|RIGHT JOYSTICK <0\|1> <timestamp_ns>` | 仅接受 `JOYSTICK` 键名 |
| 位姿模式配置 | `CFG POSE_MODE <0\|1> <timestamp_ns>` | `0 -> "gripper"`，`1 -> "hand"` |
| 控制模式 | `MODE <string> [timestamp_ns]` | 发布至 `vr/control_mode` |
| 标定完成 | `CALIBRATE_DONE [timestamp_ns]` | 发布至 `vr/calibrate_done` |

### 1.3 输入校验与时钟单调门控（`acceptPoseClock`）

对 5 路位姿流（`0`=左相对、`1`=右相对、`2`=左绝对、`3`=右绝对、`4`=头显）分别实施独立门控：
1. 拦截负 `timestamp_ns`、任意非有限坐标以及 `norm^2 <= 1e-12` 的非法四元数。
2. 强制每路正时间戳**严格递增**（重复或乱序包在发布位姿、扳机、Grip、按键前即整体丢弃）；保留 `timestamp_ns == 0` 兼容无时间戳旧发送端。
3. **静默自动重置（`stamp_mode == "receive"`）**：若某路静默超过 `2.0 s` 后收到非单调/复位时间戳，自动清零基线 `last_source_ns_[stream] = 0` 并放行；静默 `<= 2.0 s` 则拒收。
4. **`stamp_mode == "source_ros"`**：要求 `timestamp_ns > 0` 且 `-0.02 s <= (receive_ros_ns - timestamp_ns) <= source_max_age_s`（默认 `0.25 s`）。
5. **时钟诊断话题**：发布 `vr/packet_clock`（`std_msgs/msg/Int64MultiArray`，队列深度 `1`）：`[1, stream, raw_source_ns, receive_ros_ns, accepted(0|1), cumulative_rejections]`。

### 1.4 发布话题与启动参数（均为相对名称，不支持动态热更）

| 话题名称 | 消息类型 | QoS 配置 | 数据来源 |
| --- | --- | --- | --- |
| `pico_{left,right}_controller/pose` | `geometry_msgs/msg/PoseStamped` | 深度 `1` | 相对手部（`frame_id = "pico_hmd"`） |
| `pico_{left,right}_controller/{trigger,grip,rate}` | `std_msgs/msg/Float32` | 深度 `10` | 相对手部（注：每帧手部包会同时更新左右 `rate`） |
| `pico_right_controller/button_{a,b}` / `pico_left_controller/button_{x,y}` | `std_msgs/msg/Bool` | 深度 `10` | 相对手部面板按键 |
| `pico_{left,right}_controller/joystick` / `button_joystick` | `Float32MultiArray` / `Bool` | 深度 `10` | `JOY` / `BTN ... JOYSTICK` |
| `vr/{left,right}/pose_absolute`、`vr/head/pose` | `geometry_msgs/msg/PoseStamped` | 深度 `1` | 绝对手部与头显 |
| `vr/{left,right}/{trigger,grip}`、`vr/rate` | `std_msgs/msg/Float32` | 深度 `10` | 绝对手部 |
| `vr/right/button_{a,b}`、`vr/left/button_{x,y}` | `std_msgs/msg/Bool` | 深度 `10` | 绝对手部 |
| `vr/controller_pose_mode`、`vr/control_mode`、`vr/calibrate_done` | `String` / `String` / `Bool` | 深度 `10` | `CFG` / `MODE` / `CALIBRATE_DONE` |
| `vr/packet_clock` | `std_msgs/msg/Int64MultiArray` | 深度 `1` | 逐包时钟校验统计 |

**启动参数**：`listen_address`（`"0.0.0.0"`）、`listen_port`（`5100`）、`frame_id`（`"pico_hmd"`）、`stamp_mode`（`"receive"` | `"source_ros"`，只读）、`source_max_age_s`（`0.25`，只读）、`publish_tf`（`false`，开启时广播 `frame_id -> pico_{left,right}_controller`），以及 28 项话题/坐标系名称覆盖参数。

---

## 2. `openarmx_cartesian_vr_adapter`

元信息：`openarmx_cartesian_vr_adapter`，`ament_cmake`（C++17、Eigen3），许可证 `CC-BY-NC-SA-4.0`。编译生成两个零逆解中转节点。

### 2.1 主力节点：`vr_cartesian_rt_mapper`（`launch/vr_cartesian_rt_mapper.launch.py`）

面向 250 Hz 进程内实时控制器 `openarmx_cartesian_controller`（同时适配 `execution:=unified` 四合一 Mux 模式与 `execution:=cartesian_rt` 模式），**不做逆解也不查 TF**。

#### 控制周期与安全状态机（`tick()` 默认 `250 Hz`，限幅 `[10, 500] Hz`）

1. **独立夹爪直通**：只要 `gripper_enable == true` 且 `now - trigger_arrival <= input_timeout_s`，即向 `{side}_{gripper_topic_suffix}` 发布 `gripper_open_m + trigger * (gripper_close_m - gripper_open_m)`（不受 Grip 离合限制）。
2. **新鲜度与离合门控**：要求 `vr_pose` 有效且年龄 `<= input_timeout_s`（`0.20 s`），同时 `grip` 年龄 `<= input_timeout_s` 且 `grip >= grip_threshold`（`0.5`）。否则清除 `engaged_[side]` 与 `jump_latched_[side]` 并停止发布 `target_pose`（底层控制器平稳保持当前位姿）。
3. **会话锚定**：Grip 上升沿等待 `current_pose` 新鲜（`<= 0.5 s`），锁存 `robot_anchor = current_pose`、`vr_anchor = vr_pose`、`prev_vr_pose = vr_pose`、`session_start_time = now`，并立即发布首帧 `robot_anchor`。
4. **防遮挡瞬移保护（`vr_jump_guard_enable = true`）**：每收到新序号 VR 帧，计算相邻帧位移 `dp` 与测地旋转角 `drot`；若 `!isfinite(dp) || !isfinite(drot) || dp > max_vr_jump_pos_m (0.12 m) || drot > max_vr_jump_rot_rad (0.60 rad)`，置位 `jump_latched_[side] = true` 并停止推流，直至操作者松开并重新按住 Grip。
5. **相对位姿映射与软启动插值**：
   - 软启动因子：$\alpha = \mathrm{clamp}\!\left(\frac{t - t_{\text{start}}}{T_{\text{soft}}}, 0, 1\right)$（默认 $T_{\text{soft}} = 0.30\,\text{s}$）。
   - 手柄相对变换：$\Delta = T_{\text{vr,anchor}}^{-1}\,T_{\text{vr}}$。
   - 目标平移：$p_{\text{target}} = p_{\text{robot,anchor}} + \alpha\,R_{\text{robot,anchor}}\,A_{\text{side}}\,(\text{scale} \odot \Delta_p)$。
   - 目标姿态：$R_{\Delta,\text{robot}} = M_{\text{side}}\,\Delta_R\,M_{\text{side}}^T$，$R_{\text{target}} = R_{\text{robot,anchor}}\,\mathrm{slerp}(I, R_{\Delta,\text{robot}}, \alpha)$。
6. **保留原生节拍发布**：仅在（a）收到新 VR 样本、（b）处于 `blend < 1` 软启动阶段或（c）静止时 `25 Hz`（`>= 0.04 s`）心跳到期时发布 `target_pose`，避免重复发旧帧破坏下游控制器的速度前馈差分计算。

#### ROS 2 接口（`vr_cartesian_rt_mapper`）

| 方向 | 话题名称 | 消息类型 | QoS 配置 |
| --- | --- | --- | --- |
| 订阅 | `pico_{left,right}_controller/pose` | `geometry_msgs/msg/PoseStamped` | `SensorDataQoS`（BestEffort） |
| 订阅 | `pico_{left,right}_controller/{grip,trigger}` | `std_msgs/msg/Float32` | 深度 `10` |
| 订阅 | `{left,right}_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | 深度 `10` |
| 发布 | `{left,right}_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`、`BestEffort`、`Volatile` |
| 发布 | `{left,right}_{gripper_topic_suffix}` | `std_msgs/msg/Float64MultiArray` | 深度 `1`（单元素数组 `[opening_m]`） |

#### 完整参数表（`vr_cartesian_rt_mapper`，均为启动参数）

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `arm_selection` | `string` | `"both"` | `"both"`、`"left"` 或 `"right"` |
| `base_frame` | `string` | `"openarmx_body_link0"` | `current_pose` 缺省 `frame_id` 时的回退基坐标系 |
| `control_rate` | `double` | `250.0`（`Hz`） | 内部定时轮询频率（限幅 `[10, 500]`） |
| `input_timeout_s` | `double` | `0.20`（`s`） | VR 位姿/离合/扳机超时阈值 |
| `grip_threshold` | `double` | `0.5` | 离合触发阈值（`[0, 1]`） |
| `soft_start_s` | `double` | `0.30`（`s`） | 软启动过渡时长 |
| `vr_jump_guard_enable` | `bool` | `true` | 是否开启单帧防遮挡跳变锁存 |
| `max_vr_jump_pos_m` | `double` | `0.12`（`m`） | 单帧允许最大位置跳变 |
| `max_vr_jump_rot_rad` | `double` | `0.60`（`rad`） | 单帧允许最大旋转跳变 |
| `gripper_enable` | `bool` | `true` | 是否启用扳机夹爪直通 |
| `gripper_open_m` / `gripper_close_m` | `double` | `0.0` / `0.04`（`m`） | 扳机映射起止行程 |
| `gripper_topic_suffix` | `string` | `"gripper_controller/commands"` | 拼接于 `{side}_` 之后 |
| `position_scale_xyz` | `double[3]` | `[1.0, 1.0, 1.0]` | 正有限三轴位移缩放向量 |
| `{left,right}_axis_matrix` | `double[9]` | `I3` | 合法 `SO(3)` 平移轴对齐矩阵 |
| `{left,right}_orientation_matrix` | `double[9]` | `I3` | 合法 `SO(3)` 旋转轴对齐矩阵 |

### 2.2 备选节点：`cartesian_vr_adapter`（`launch/cartesian_vr_adapter.launch.py`）

面向基于 KDL 的 CSP 笛卡尔轨迹控制器 `openarmx_cartesian_trajectory_controller`（由 `openarmx_bringup/launch/openarmx.cartesian_vr.launch.py` 联启）：
- 通过 TF `base_frame -> openarmx_{left,right}_link7_pico`（超时 `50 ms`）获取锚点；
- 按住 Grip 时以 `250 Hz` 向 `{side}_joint_trajectory_controller/cartesian_reference` 发布单点 `MultiDOFJointTrajectory`（`time_from_start = trajectory_duration_s = 0.04 s`）；
- 仅在按住 Grip 且输入新鲜时向 `{side}_gripper_controller/commands` 发布 `{trigger * 0.04}`；
- 默认 `position_scale_xyz = [1.0, 1.0, 0.9]`、`input_timeout_s = 0.10 s`，不包含软启动、跳变锁存及原生节拍过滤。

## 3. 运行注意事项

- **启动参数生效机制**：`openarmx_teleop_bridge_vr_node` 与 `vr_cartesian_rt_mapper` 均未注册动态参数回调，修改参数后需重启节点生效。
- **O6 灵巧手与裸法兰**：未装配平行夹爪时请将 `vr_cartesian_rt_mapper` 的 `gripper_enable` 设为 `false`。
- **与 `openarmx_ik_control_panel` 的关系**：当前零逆解 VR 映射节点仅由手柄物理 Grip 离合控制，不再订阅 `openarmx_teleop_vr/ik_enable_override`。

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
