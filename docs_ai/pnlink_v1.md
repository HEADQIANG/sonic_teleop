# PN-Link -> SONIC ZMQ v1 遥操作实施计划

本文描述一条最小改动链路：继续使用 PN-Link SDK 已有的 Unitree G1 retarget 结果，通过 ROS2 `JointState` 转成 SONIC ZMQ Protocol v1，让 SONIC 以 joint-based encode mode 0 跟踪 29 维 G1 关节参考。

目标不是改 SONIC 控制器、机器人模型或安全限制，而是在现有 PN-Link ROS2 输出和 SONIC ZMQ 输入之间增加一个薄桥接层。

## 0. 结论

PN-Link 侧 `mocap_main_robot_ros2.py` 已经通过 `MCPRobot` 和 `unitree_g1/retarget.json` 把人体动捕 retarget 成 G1 风格机器人关节角，并发布为 `/joint_states`。这类数据更适合走 SONIC Protocol v1：

```text
PN-Link SDK
  -> MCPRobot(unitree_g1/retarget.json)
  -> ROS2 /joint_states, sensor_msgs/JointState, 53 joints
  -> 新增 pnlink_ros2_v1_bridge.py
  -> SONIC ZMQ topic=pose, version=1
  -> gear_sonic_deploy --input-type zmq
  -> MuJoCo sim
  -> 真机低幅验证
```

相对 v3，v1 避免了 PN-Link 人体骨架到 SMPL 24 点全局姿态的高度/root 语义问题。代价是 v1 会更直接地把 retarget 后的机器人关节角作为 motion reference，所以桥接层必须严格处理关节顺序、限位、速度、启动渐入和暂停恢复。

## 1. 关联文件

实施前需要核对这些文件：

| 文件 | 用途 | 是否计划修改 |
|---|---|---|
| `docs_ai/pnlink_v1.md` | 本计划文档 | 是 |
| `/mnt/test/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/mocap_main_robot_ros2.py` | PN-Link -> ROS2 `JointState` 发布端 | 否，优先保持不动 |
| `/mnt/test/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/unitree_g1/retarget.json` | PN-Link G1 retarget 配置和 53 关节名 | 否，除非单独做 PN-Link 标定 |
| `docs/source/tutorials/zmq.md` | SONIC ZMQ v1/v3 协议说明 | 否 |
| `gear_sonic/utils/teleop/zmq/zmq_planner_sender.py` | `pack_pose_message()` 打包函数 | 否，直接复用 |
| `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/zmq_endpoint_interface.hpp` | C++ ZMQ 接收端字段校验 | 否 |
| `gear_sonic/data_process/convert_soma_csv_to_motion_lib.py` | 29 维 IsaacLab/MuJoCo 重排参考 | 否 |
| `decoupled_wbc/control/robot_model/supplemental_info/g1/g1_supplemental_info.py` | G1 关节限位参考 | 否 |
| `gear_sonic/scripts/pnlink_ros2_v1_bridge.py` | ROS2 -> ZMQ v1 桥 | 已实施，当前只使用 `body_quat_w=identity` |

本计划不修改 MuJoCo 模型、URDF、XML、关节限位、扭矩限制、碰撞检测和急停逻辑。

## 2. 数据来源确认

PN-Link ROS2 输出来自：

```text
mocap_main_robot_ros2.py
  MCPAvatar(avatar_handle)
  robot.update_robot(avatar)
  robot.run_robot_step()
  real_time_data = json.loads(robot.get_robot_ros_frame_json()[0])
  JointState.name = unitree_g1/retarget.json::urdfJointNames
  JointState.position = real_time_data["joint_positions"][name]
```

当前 `unitree_g1/retarget.json::urdfJointNames` 是 53 个关节：

- 29 个 G1 本体关节：双腿、腰、双臂、双腕。
- 24 个手指关节：`R_*` 和 `L_*`。

SONIC v1 的 `joint_pos` 只接收 29 维 G1 本体关节，不能直接发送完整 53 维 `JointState.position`。

## 3. SONIC v1 必需字段

`docs/source/tutorials/zmq.md` 里 v1 说明要求：

| 字段 | shape | dtype | 说明 |
|---|---:|---|---|
| `joint_pos` | `[N, 29]` | `float32` | IsaacLab order 的 29 个 G1 关节角，单位 rad |
| `joint_vel` | `[N, 29]` | `float32` | IsaacLab order 的 29 个 G1 关节速度，单位 rad/s |

C++ 接收端还会要求 common fields：

| 字段 | shape | dtype | 说明 |
|---|---:|---|---|
| `body_quat_w` 或 `body_quat` | `[N, 4]` 或 `[N, 1, 4]` | `float32` | root/body quaternion，wxyz |
| `frame_index` | `[N]` | `int64` | 单调递增帧号 |

推荐第一版消息：

```python
pose_data = {
    "joint_pos": joint_pos_buffer.astype(np.float32),       # [N, 29]
    "joint_vel": joint_vel_buffer.astype(np.float32),       # [N, 29]
    "body_quat_w": body_quat_buffer.astype(np.float32),     # [N, 4], first use identity
    "frame_index": frame_index_buffer.astype(np.int64),     # [N]
}
msg = pack_pose_message(pose_data, topic="pose", version=1)
```

注意：同一次 ZMQ streaming session 里不能从 v3 切到 v1 或从 v1 切到 v3。C++ 接收端检测到 protocol version 改变会禁用当前 streaming，这是安全行为。

## 4. 29 维关节重排

PN-Link `JointState.name` 当前基本是 MuJoCo/URDF 顺序，而且左腕在手指之后。SONIC v1 `joint_pos` 需要 IsaacLab order。必须按名字取值，不允许按前 29 个位置直接切片。

建议在桥接脚本中固化以下 IsaacLab order：

| idx | joint name |
|---:|---|
| 0 | `left_hip_pitch_joint` |
| 1 | `right_hip_pitch_joint` |
| 2 | `waist_yaw_joint` |
| 3 | `left_hip_roll_joint` |
| 4 | `right_hip_roll_joint` |
| 5 | `waist_roll_joint` |
| 6 | `left_hip_yaw_joint` |
| 7 | `right_hip_yaw_joint` |
| 8 | `waist_pitch_joint` |
| 9 | `left_knee_joint` |
| 10 | `right_knee_joint` |
| 11 | `left_shoulder_pitch_joint` |
| 12 | `right_shoulder_pitch_joint` |
| 13 | `left_ankle_pitch_joint` |
| 14 | `right_ankle_pitch_joint` |
| 15 | `left_shoulder_roll_joint` |
| 16 | `right_shoulder_roll_joint` |
| 17 | `left_ankle_roll_joint` |
| 18 | `right_ankle_roll_joint` |
| 19 | `left_shoulder_yaw_joint` |
| 20 | `right_shoulder_yaw_joint` |
| 21 | `left_elbow_joint` |
| 22 | `right_elbow_joint` |
| 23 | `left_wrist_roll_joint` |
| 24 | `right_wrist_roll_joint` |
| 25 | `left_wrist_pitch_joint` |
| 26 | `right_wrist_pitch_joint` |
| 27 | `left_wrist_yaw_joint` |
| 28 | `right_wrist_yaw_joint` |

这相当于使用 `gear_sonic/data_process/convert_soma_csv_to_motion_lib.py` 里的 `MJ_TO_IL` 反推出 IsaacLab 顺序：

```text
MJ_TO_IL = [
  0, 3, 6, 9, 13, 17,
  1, 4, 7, 10, 14, 18,
  2, 5, 8,
  11, 15, 19, 21, 23, 25, 27,
  12, 16, 20, 22, 24, 26, 28,
]
```

实现要求：

- 每帧先构造 `name_to_position = dict(zip(msg.name, msg.position))`。
- 检查 29 个必需关节全部存在。
- 缺任一关节时不发布 ZMQ，打印缺失列表。
- 忽略 `R_thumb_*`、`L_thumb_*` 等 PN-Link 手指关节，第一版不经 v1 主体通道发送。

## 5. 速度、频率和插值

当前 PN-Link ROS2 `JointState.velocity` 为空，因此 v1 桥必须差分生成速度：

```text
joint_vel[t] = (joint_pos[t] - joint_pos[t-1]) / dt
```

处理要求：

- 使用 ROS2 header stamp 计算 `dt`，异常时用本地到达时间回退。
- 若 `dt <= 0` 或 `dt > 0.5s`，丢弃当前速度，使用 0 或上一帧速度低通值。
- 对 `joint_vel` 做限幅，第一版建议 `[-8, 8] rad/s`，真机前再降到 `[-2, 2] rad/s` 或更低。
- 对 `joint_pos` 做一阶低通，默认 `alpha=0.35`，可用参数关闭。
- 对发送频率做重采样。PN-Link 如果只有约 10Hz，建议桥以 30Hz 或 50Hz 发布，内部用最后两帧线性插值。
- 每个 ZMQ 消息建议先发 `N=5` 小窗口，和 PICO streamer 的 chunk 习惯一致；调试时可 `N=1` 降低复杂度。

当前桥接脚本已使用 ROS2 header stamp 优先计算新 PN-Link 帧的 `dt`，异常时回退本地到达时间，仍异常则速度置零；重复发布同一 PN-Link 帧时使用本地发布周期计算滤波输出速度。`chunk-size > 1` 时发送最近 N 个已发布安全帧组成的滚动窗口；首次 chunk 会用同一姿态填充满 N 帧，但 `frame_index` 保持连续递增。它不是未来预测窗口。

## 6. 安全策略

桥接层必须保留和加强安全约束，不允许删除机器人已有安全逻辑。

### 6.1 关节限位

桥内使用 G1 29 维限位表进行二次 clamp。第一版采用 `g1_supplemental_info.py` 中的范围：

```text
left_hip_pitch_joint      [-2.5307, 2.8798]
left_hip_roll_joint       [-0.5236, 2.9671]
left_hip_yaw_joint        [-2.7576, 2.7576]
left_knee_joint           [-0.087267, 2.8798]
left_ankle_pitch_joint    [-0.87267, 0.5236]
left_ankle_roll_joint     [-0.2618, 0.2618]
right_hip_pitch_joint     [-2.5307, 2.8798]
right_hip_roll_joint      [-2.9671, 0.5236]
right_hip_yaw_joint       [-2.7576, 2.7576]
right_knee_joint          [-0.087267, 2.8798]
right_ankle_pitch_joint   [-0.87267, 0.5236]
right_ankle_roll_joint    [-0.2618, 0.2618]
waist_yaw_joint           [-2.618, 2.618]
waist_roll_joint          [-0.52, 0.52]
waist_pitch_joint         [-0.52, 0.52]
left_shoulder_pitch_joint [-3.0892, 2.6704]
left_shoulder_roll_joint  [0.19, 2.2515]
left_shoulder_yaw_joint   [-2.618, 2.618]
left_elbow_joint          [-1.0472, 2.0944]
right_shoulder_pitch_joint [-3.0892, 2.6704]
right_shoulder_roll_joint [-2.2515, -0.19]
right_shoulder_yaw_joint  [-2.618, 2.618]
right_elbow_joint         [-1.0472, 2.0944]
wrist joints              use existing wrist limits
```

如果 PN-Link 的 `retarget.json` 和 SONIC supplemental limit 不一致，桥接层先采用更保守范围。实际运行中打印 clamp 计数：

```text
[pnlink-v1] clamp left_shoulder_roll_joint: raw=-0.0377 -> safe=0.1900
```

### 6.2 启动渐入

启动时不要立刻发布操作者当前姿态：

1. 收到第一帧后缓存为 `target_q`。
2. 读取或设定安全站立姿态 `safe_q0`。
3. 在 `ramp_time=2.0s` 内从 `safe_q0` 插值到 `target_q`。
4. ramp 期间限制每步最大变化量，默认 `0.02 rad/frame`。

第一版可把 `safe_q0` 设为零姿态加小幅站立修正，也可以从当前机器人 measured q 初始化。真机前必须使用 measured q 初始化，避免突跳。

当前桥支持两种显式初始化方式：

```text
--safe-q-file <json>
--measured-q-topic <robot_joint_state_topic>
```

`--safe-q-file` 支持 29 维数组、`{"joint_pos": [...]}`、JointState 风格 `{"name": [...], "position": [...]}`，或 joint-name 到数值的映射。`--measured-q-topic` 会订阅一个真实机器人 measured `JointState`，拿到完整 29 维后才开始发布。

### 6.3 分阶段放开自由度

建议桥支持 `--mode`：

| mode | 行为 | 用途 |
|---|---|---|
| `upper` | 腿和腰固定到安全站立姿态，只发布双臂和双腕 | 第一阶段验证左右、方向、频率 |
| `waist_upper` | 腿固定，腰+双臂+双腕生效 | 第二阶段验证躯干 |
| `full_low_gain` | 29 维都生效，但腿/腰混合比例小 | 第三阶段仿真 |
| `full` | 29 维全量生效 | 只在仿真稳定后进入 |

混合公式：

```text
safe_q = q_stand
target_q = pnlink_q
publish_q[j] = safe_q[j] + scale[group] * (target_q[j] - safe_q[j])
```

默认比例：

```text
legs: 0.0
waist: 0.0
arms: 1.0
wrists: 1.0
```

真机初次低幅测试建议：

```text
legs: 0.0
waist: 0.2
arms: 0.3
wrists: 0.3
```

### 6.4 异常帧处理

桥遇到以下情况必须停止发布或保持上一安全帧：

- `JointState.name` 和 `position` 长度不一致。
- 29 个必需关节缺失。
- 任意值为 NaN/Inf。
- 单帧关节跳变超过 `max_delta_rad`。
- PN-Link 数据超过 `stale_timeout`，默认 0.3s。
- ZMQ 发布失败连续超过阈值。

## 7. 桥接脚本设计

建议新增：

```text
gear_sonic/scripts/pnlink_ros2_v1_bridge.py
```

职责：

- 订阅 `/joint_states`。
- 按名字抽取 29 个本体关节。
- 重排到 IsaacLab order。
- 过滤、限位、缩放、插值。
- 计算 `joint_vel`。
- 生成 `body_quat_w` 和 `frame_index`。
- 调用 `pack_pose_message(..., version=1)`。
- ZMQ PUB 到 `tcp://*:5556`，topic=`pose`。
- 提供 dry-run、自测、日志和频率统计。

建议参数：

```text
--ros-topic /joint_states
--bind tcp://*:5556
--topic pose
--publish-hz 50
--chunk-size 5
--mode upper|waist_upper|full_low_gain|full
--lowpass-alpha 0.35
--max-vel-rad-s 8.0
--max-delta-rad 0.35
--ramp-time 2.0
--stale-timeout 0.3
--safe-q-file <json>
--measured-q-topic <robot_joint_state_topic>
--body-quat-source identity|pnlink-root
--dry-run
--print-rate
--print-joints
--self-test-pack
```

### 7.1 类结构

```text
PnlinkJointStateBuffer
  - 保存最近 PN-Link JointState
  - 检查 stamp、完整性、stale

G1IsaacLabMapper
  - name -> 29 维 IsaacLab order
  - 缺失关节报告
  - 关节限位表

SafetyFilter
  - clamp
  - low-pass
  - velocity/delta limit
  - group scale
  - startup ramp

V1PoseBuilder
  - joint_pos [N,29]
  - joint_vel [N,29]
  - body_quat_w [N,4]
  - frame_index [N]

ZmqV1Publisher
  - pack_pose_message(version=1)
  - socket.send()
```

### 7.2 是否处理手指

第一版不处理 PN-Link 24 个手指关节，因为 SONIC v1 motion `joint_pos` 只有 29 维本体关节。

后续可选两条路线：

- 如果使用 Dex3 手，可以把 PN-Link 手指压缩成 `left_hand_joints [7]` 和 `right_hand_joints [7]` 作为 optional fields。
- 如果使用 Dex1 夹爪，参考 `g1_dex1_gripper_ik_solver.py` 或现有 Dex1 bridge，把 PN-Link 手指开合映射成 2 维夹爪命令。

手部扩展必须单独验证，不阻塞 v1 本体链路。

## 8. body_quat_w 策略

v1 接收端要求 `body_quat_w` 或 `body_quat`。第一版使用 identity：

```text
body_quat_w = [1, 0, 0, 0]
```

这样先验证 29 维关节跟踪，不把 PN-Link root/yaw 引入问题空间。

当前实现中如果选择 `--body-quat-source pnlink-root` 会直接退出报错，避免用户误以为 root heading 已经生效。只有在 PN-Link root rotation 被发布、坐标系和 wxyz/xyzw 顺序验证后，才应打开该路径。

第二版再考虑使用 PN-Link `MCPRobot.get_robot_root_rotataion()`：

- 注意函数名当前拼写为 `get_robot_root_rotataion`。
- SDK 返回疑似 xyzw，需要确认后转成 SONIC 需要的 wxyz。
- 只允许 yaw 或平滑后的 root heading 进入，不直接把剧烈 root roll/pitch 发给真机。

## 9. 实施里程碑

### Milestone A: 文档和协议确认

目标：确认 v1 所需字段、29 维顺序、PN-Link 输出关节名。

验收：

- `docs_ai/pnlink_v1.md` 完成。
- 能说明为什么不是直接发送 53 维。
- 能说明 v1 仍需 `body_quat_w` 和 `frame_index`。

### Milestone B: 离线自测桥

目标：不启动 ROS2，仅用模拟 `JointState` 数据验证重排和 ZMQ 打包。

实施：

- 新增 `--self-test-pack`。
- 构造包含 53 个 PN-Link 名称的假数据。
- 输出 `joint_pos.shape == (N, 29)`。
- 打包 `version=1`，解析 header，确认 fields。

验收命令：

```bash
source .venv_teleop/bin/activate
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --self-test-pack
```

期望输出：

```text
PN-Link v1 pack self-test ok
version=1 topic=pose
joint_pos shape=[5,29]
joint_vel shape=[5,29]
body_quat_w shape=[5,4]
frame_index shape=[5]
```

### Milestone C: ROS2 dry-run

目标：订阅 `/joint_states`，只打印，不发 ZMQ。

启动 PN-Link：

```bash
cd /mnt/test/yuelk_project/ATEC/PNlink_mocap/mocapapi_python
source /opt/ros/humble/setup.bash
PNLINK_LOCAL_IP=<local-ip> PNLINK_SERVER_IP=<server-ip> python3 mocap_main_robot_ros2.py
```

启动 dry-run：

```bash
PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:. \
/usr/bin/python3 gear_sonic/scripts/pnlink_ros2_v1_bridge.py \
  --dry-run \
  --print-rate \
  --print-joints \
  --mode upper
```

验收：

- 能持续收到 `/joint_states`。
- 29 个必需关节全部存在。
- 打印 PN-Link 输入频率和桥接发布频率。
- clamp 计数可见。
- 无 NaN/Inf。

### Milestone C2: PN-Link G1 目标姿态可视化

目标：不启动 deploy/WBC，仅把 PN-Link retarget 后的 G1 目标关节角写进 MuJoCo viewer，直接检查重定向姿态是否合理。

推荐路径：先运行 PN-Link bridge，让它发布 ZMQ v1；再用 sim venv 启动 viewer 连接 ZMQ。这样不需要在同一个 Python 里同时加载 ROS2 `rclpy` 和 MuJoCo。

```bash
# Terminal 1: bridge, no --dry-run
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source /opt/ros/jazzy/setup.bash

PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:. \
/usr/bin/python3 gear_sonic/scripts/pnlink_ros2_v1_bridge.py \
  --mode upper \
  --publish-hz 50 \
  --chunk-size 5 \
  --raw-bind tcp://*:5558 \
  --raw-topic pose_raw \
  --print-rate
```

```bash
# Terminal 2: filtered target viewer
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source ~/.venvs/sonic_teleop_sim/bin/activate

PYTHONPATH=. \
python gear_sonic/scripts/pnlink_v1_target_viewer.py \
  --source zmq \
  --connect tcp://localhost:5556 \
  --hand-type dex1 \
  --print-rate
```

```bash
# Terminal 3: raw/clamped target viewer, optional
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source ~/.venvs/sonic_teleop_sim/bin/activate

PYTHONPATH=. \
python gear_sonic/scripts/pnlink_v1_target_viewer.py \
  --source zmq \
  --connect tcp://localhost:5558 \
  --topic pose_raw \
  --hand-type dex1 \
  --print-rate
```

当前机器上 `~/.venvs/sonic_teleop_sim` 是 Python 3.10，而 ROS2 Jazzy 的 `rclpy` 是 Python 3.12，因此不要把 `mujoco` 安装到 `/usr/bin/python3` 里，也不要使用 `pip --break-system-packages`。推荐让 bridge 用 `/usr/bin/python3` 负责 ROS2，让 viewer 用 sim venv 负责 MuJoCo，中间通过 ZMQ 解耦。

说明：

- `tcp://localhost:5556 topic=pose` 显示 bridge 已过滤后的 v1 `joint_pos`，mode 由正在运行的 bridge 决定。
- `tcp://localhost:5558 topic=pose_raw` 显示 PN-Link retarget 后的本体 29 维目标，位置在关节限位内，但不经过 mode 缩放、低通、delta 限幅和启动 ramp，适合定位坏传感器导致的异常姿态。
- 该 viewer 只做 `mj_forward()` 姿态显示，不跑 policy，不发电机命令，不修改 MuJoCo/URDF/XML。
- MuJoCo viewer 中按 `R` 可重置可视化根姿态；关闭窗口或 `Ctrl+C` 退出。
- 如果左腿 PN-Link 传感器异常，`raw` 中可能看到腿部贴限位；`upper` 中腿和腰应冻结在安全姿态。

### Milestone D: ZMQ v1 -> C++ 接收端

目标：桥开始发布 ZMQ v1，C++ deploy 能建立 Protocol version 1。

终端 1：MuJoCo sim。

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source .venv_sim/bin/activate
PYTHONUNBUFFERED=1 PYTHONPATH=. python gear_sonic/scripts/run_sim_loop.py --gripper-type dex1
```

终端 2：C++ deploy。

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop/gear_sonic_deploy
bash deploy.sh --input-type zmq \
  --zmq-host localhost \
  --zmq-port 5556 \
  --zmq-topic pose \
  --zmq-conflate \
  sim
```

终端 3：PN-Link v1 bridge。

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source /opt/ros/humble/setup.bash
source .venv_teleop/bin/activate
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py \
  --mode upper \
  --publish-hz 50 \
  --chunk-size 5 \
  --max-vel-rad-s 4.0 \
  --print-rate
```

验收：

- C++ 端打印或能确认 `Protocol version 1 established`。
- 不出现 `Version 1 missing required fields`。
- 不出现 `Missing required field 'body_quat'`。
- 不出现 `Frame count mismatch between joint_pos and joint_vel`。

### Milestone E: MuJoCo 上身验证

目标：只放开上肢，确认左右、方向、延迟、腕部顺序。

步骤：

1. C++ 端按 `]` 启动控制。
2. MuJoCo 端按 `9` 放到地面。
3. C++ 端按 `ENTER` 开启 ZMQ streaming。
4. 操作者缓慢做这些动作：
   - 左臂前抬。
   - 右臂前抬。
   - 左右肘弯曲。
   - 左右腕 roll/pitch/yaw。
5. 发现左右或符号错误，只改桥接映射/符号，不改机器人限位和控制器安全逻辑。

验收：

- 机器人不明显下蹲或摔倒，因为 legs 固定。
- 左右臂没有交换。
- 腕部 index 23-28 生效且方向可解释。
- 暂停和恢复无大跳变。

### Milestone F: 腰部和下肢低幅验证

目标：逐步放开腰和腿，不追求一步到位全身遥操作。

建议顺序：

```bash
# 腿固定，腰低幅
--mode waist_upper --max-vel-rad-s 3.0

# 全身低幅
--mode full_low_gain --max-vel-rad-s 2.0

# 仿真稳定后再全量
--mode full --max-vel-rad-s 2.0
```

每个阶段至少验证：

- 原地站立 60s 不摔倒。
- 慢速左右转腰。
- 慢速小幅抬腿或屈膝。
- streaming 暂停/恢复。
- stale timeout 后机器人保持安全姿态或停止更新。

### Milestone G: 真机低幅验证

真机前置条件：

- MuJoCo 中 `upper`、`waist_upper`、`full_low_gain` 均通过。
- 桥接层 clamp、velocity limit、stale timeout 均已打印验证。
- C++ 端急停 `O` 可用。
- 现场有人手靠近急停。
- 首次真机只使用 `upper` 或极低比例 `waist_upper`。

真机首次建议参数：

```bash
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py \
  --mode upper \
  --publish-hz 50 \
  --chunk-size 5 \
  --max-vel-rad-s 1.0 \
  --max-delta-rad 0.05 \
  --ramp-time 5.0 \
  --stale-timeout 0.2 \
  --measured-q-topic <robot_measured_joint_states> \
  --print-rate
```

如果现场暂时没有 measured `JointState` topic，应先离线保存当前机器人 29 维姿态为 JSON，并用 `--safe-q-file <json>` 启动；不要在真机首次测试中依赖默认零姿态。

禁止事项：

- 未经明确许可，不删除或放宽关节限位。
- 未经明确许可，不删除扭矩限制、碰撞检测、急停逻辑。
- 未经明确许可，不直接在真机上使用 `--mode full`。
- 不在同一个 streaming session 中混发 v1 和 v3。

## 10. 预期问题和定位方法

| 现象 | 可能原因 | 排查 |
|---|---|---|
| C++ 报 `Version 1 missing required fields` | 没发 `joint_pos` 或 `joint_vel` | 打印 ZMQ header |
| C++ 报 `Missing required field 'body_quat'` | 没发 `body_quat_w` | 确认 field name |
| 机器人动作乱序 | 直接用了前 29 个关节，没有按 IsaacLab order | 打印 29 维映射表 |
| 左右腕不对 | PN-Link 53 关节里左腕在手指后，index 容易错 | 按名字取 `left_wrist_*` |
| 上身可以但全身摔倒 | 下肢 retarget 姿态贴限位或频率太低 | 先 `upper`，再低比例下肢 |
| 启动瞬间猛跳 | 未从安全姿态渐入 | 开启 ramp，真机用 measured q |
| 动作抖 | PN-Link 帧率低或速度差分噪声大 | 低通、插值、降速度 |
| 暂停恢复猛跳 | 恢复时操作者姿态和机器人当前姿态差太大 | 恢复前重新 ramp |

## 11. 最小实现清单

第一轮只做这些：

1. 新增 `gear_sonic/scripts/pnlink_ros2_v1_bridge.py`。
2. 实现 29 维 name-based mapping。
3. 实现 `joint_vel` 差分。
4. 实现 `body_quat_w = identity`。
5. 实现 `frame_index` 单调递增。
6. 实现 `pack_pose_message(..., version=1)`。
7. 实现 `--dry-run` 和 `--self-test-pack`。
8. 实现 `--mode upper`。
9. 实现限位 clamp、速度限幅、NaN/Inf 检查。
10. 实现 `--safe-q-file` / `--measured-q-topic` 的安全姿态初始化。
11. 实现 stale 恢复后的重新 ramp。
12. 在 MuJoCo 里完成 `upper` 验证。

第二轮再做：

1. `waist_upper` 和 `full_low_gain`。
2. 更严格的 future-window 插值发布到 50Hz。
3. 可选 PN-Link root yaw -> `body_quat_w`。
4. 可选 Dex3/Dex1 手部映射。
5. 真机低幅流程。

## 12. 校验指令汇总

静态导入：

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source .venv_teleop/bin/activate
PYTHONPATH=. python -c "from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message; print('pack ok')"
```

桥接脚本语法检查：

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source .venv_teleop/bin/activate
PYTHONPATH=. python -m py_compile gear_sonic/scripts/pnlink_ros2_v1_bridge.py
```

ZMQ v1 自测：

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source .venv_teleop/bin/activate
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --self-test-pack
```

ROS2 topic 检查：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /joint_states --once
```

桥接 dry-run：

```bash
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source /opt/ros/humble/setup.bash
source .venv_teleop/bin/activate
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --dry-run --print-rate --mode upper
```

MuJoCo + deploy + bridge 联调：

```bash
# Terminal 1
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source .venv_sim/bin/activate
PYTHONUNBUFFERED=1 PYTHONPATH=. python gear_sonic/scripts/run_sim_loop.py --gripper-type dex1

# Terminal 2
cd /mnt/test/yuelk_project/ATEC/sonic_teleop/gear_sonic_deploy
bash deploy.sh --input-type zmq --zmq-host localhost --zmq-port 5556 --zmq-topic pose --zmq-conflate sim

# Terminal 3
cd /mnt/test/yuelk_project/ATEC/sonic_teleop
source /opt/ros/humble/setup.bash
source .venv_teleop/bin/activate
PYTHONPATH=. python gear_sonic/scripts/pnlink_ros2_v1_bridge.py --mode upper --publish-hz 50 --chunk-size 5 --print-rate
```

## 13. 完成定义

本计划完成的定义：

- PN-Link ROS2 `/joint_states` 能稳定转成 SONIC ZMQ v1。
- C++ 接收端稳定进入 Protocol v1 / encode mode 0。
- MuJoCo 中 `upper` 模式可连续遥操作至少 5 分钟，无摔倒、无明显抖动、无字段报错。
- `waist_upper` 和 `full_low_gain` 模式在 MuJoCo 中逐步通过。
- 真机前有明确低幅参数、急停流程、恢复流程和现场安全确认。
