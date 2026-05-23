# Dex3 到 Dex1 支持改动梳理

本文按当前使用链路整理项目从“仅支持 Dex3”扩展到“支持 Dex1”的修改内容、遇到的问题和对应解决方案。顺序为：

1. VR 设备遥控
2. `run_sim_loop` 的 MuJoCo 配置
3. C++ deploy
4. 相机导出到 PICO
5. 数据采集

核心结论先放在前面：这次 Dex1 支持不是把整机改成 `g1_31dof`。身体控制、WBC policy、C++ deploy 的 body lowcmd 仍然维持 G1 29 个 body joints。Dex1 作为手部末端执行器通过新增 `HAND_TYPE` / `hand_type` 参数接入。Dex1 每只手有 2 个物理滑动关节，但上层可以把它当成一个开合夹爪使用。

---

## 0. 总体设计原则

### 原始 Dex3 链路

原项目默认末端执行器是 Dex3：

- RobotModel 使用 `g1_29dof_with_hand.urdf`。
- MuJoCo scene 使用 Dex3 机器人模型，例如 `scene_43dof.xml` 或 `scene_43dof_atec_task_b_dex3_small.xml`。
- 手部 DDS topic 固定为：
  - `rt/dex3/left/cmd`
  - `rt/dex3/right/cmd`
  - `rt/dex3/left/state`
  - `rt/dex3/right/state`
- 每只 Dex3 手 7 DOF，手部数据在 Python 和 C++ 中大量写成 7 维。

### Dex1 接入后的约定

Dex1 支持采用如下约定：

- `ROBOT_TYPE` 继续保持 `g1_29dof`。
- 新增 `HAND_TYPE: dex1` / `hand_type="dex1"` 表示末端执行器类型。
- Dex1 每只手：
  - 物理关节数：2
  - 关节名：
    - `left_dex1_finger_joint_1`
    - `left_dex1_finger_joint_2`
    - `right_dex1_finger_joint_1`
    - `right_dex1_finger_joint_2`
  - joint range：`[-0.02, 0.0245]`
- 上层遥控可以用 1 个开合量表达，但进入仿真/DDS 时展开或保持为 2 个 finger joints。
- 为了兼容 C++ deploy 仍然使用 7 维 hand buffer 的事实，VR/PICO 侧会把 Dex1 的 2 维命令 pad 到 7 维；仿真 bridge 再只取前 2 维执行。

---

## 1. VR 设备遥控

### 1.1 修改目标

VR 设备遥控需要解决两个问题：

1. 原来的 PICO / VR hand IK 默认输出 Dex3 7 DOF 手指关节。
2. Dex1 是两指夹爪，不能复用 Dex3 的拇指、食指、中指等 7 关节映射。

因此新增目标是：PICO 控制器或手部 tracking 输入仍然走原来的 VR 遥控链路，但根据 `--hand-type dex1` 切换成 Dex1 gripper IK。

### 1.2 新增 Dex1 IK solver

新增文件：

```text
gear_sonic/utils/teleop/solver/hand/g1_dex1_gripper_ik_solver.py
```

核心逻辑：

- 输入仍然是 VR hand tracking 的 25 个手部点。
- 取 thumb tip 与其他指尖之间的最小距离。
- 距离大表示张开，距离小表示闭合。
- 映射到 Dex1 joint range：
  - open：`0.0245`
  - close：`-0.02`
- 增加低通滤波，避免夹爪命令抖动。
- 当前 solver 返回 `[q, q]` 两个值，对应 Dex1 两个物理 slide joints。

关键行为：

```text
dist >= 0.10m  -> fully open  -> q = 0.0245
dist <= 0.025m -> fully close -> q = -0.02
```

### 1.3 PICO manager 增加 hand_type

修改文件：

```text
gear_sonic/scripts/pico_manager_thread_server.py
```

主要改动：

- 新增 Dex1 solver import：

```python
from gear_sonic.utils.teleop.solver.hand.g1_dex1_gripper_ik_solver import (
    G1Dex1GripperInverseKinematicsSolver,
)
```

- `init_hand_ik_solvers()` 增加 `hand_type` 参数：

```python
def init_hand_ik_solvers(hand_type: str = "dex3"):
    if hand_type == "dex3":
        ...
    elif hand_type == "dex1":
        return (
            G1Dex1GripperInverseKinematicsSolver(side="left"),
            G1Dex1GripperInverseKinematicsSolver(side="right"),
        )
```

- 命令行新增：

```bash
--hand-type dex1
```

也兼容下划线写法：

```bash
--hand_type dex1
```

### 1.4 ZMQ hand 数据兼容 7 维

问题：C++ deploy 的输入接口 `InputInterface`、`PlannerMessage` 和 hand buffer 仍然是：

```cpp
std::array<double, 7> left_hand_joints;
std::array<double, 7> right_hand_joints;
```

如果 PICO 侧直接发送 2 维 Dex1 hand joints，C++ ZMQ 解包和后续 `GetHandPose()` 会不匹配。

解决方案：PICO manager 侧新增 `_hand_joints_for_zmq()`：

```python
def _hand_joints_for_zmq(hand_joints: np.ndarray, hand_type: str) -> np.ndarray:
    if hand_type == "dex1":
        padded = np.zeros(7, dtype=np.float32)
        padded[:2] = hand_joints[:2]
        return padded
    return hand_joints
```

这样：

- 对 C++ deploy：仍然看到 7 维 hand joints，不破坏现有接口。
- 对 Dex1 仿真 bridge：订阅到 C++ 发出的 Dex3 topic 后，只使用前 2 个 joint。

### 1.5 Planner 模式下的 Dex1 手部控制

修改点：

- `PlannerStreamer` 初始化 hand IK solver 时传入 `hand_type`。
- Planner 模式中也从 trigger/grip 计算手部开合。
- `left_hand_position` / `right_hand_position` 仍写进 planner message。
- Dex1 时会输出 padded 7 维，前两维是 Dex1 finger joint 目标，其余为 0。

还加入了 Dex1 调试日志：

```text
[PlannerLoop Dex1HandDebug] LT=... RT=... raw_L=... raw_R=... zmq_L=... zmq_R=... expected close=-0.0200 open=0.0245
```

用于确认：

- trigger 是否被正确读取。
- IK 输出是否落在 Dex1 范围内。
- 进入 ZMQ 的前两维是否正确。
- C++/仿真反馈的 measured hand q 是否跟随。

### 1.6 遥控模式切换按键问题

原先存在一个实际操作问题：XRoboToolkit Remote Vision 中 B 键可能同时触发相机裁剪/显示模式变化，而遥控模式切换也会用到组合键。

处理方案：

- PICO manager 中 planner 模式切换从 `A+B` 调整为 `A+Y`。
- `X+Y` 用于切换到上一个 planner mode。
- Unity 侧测试 APK 中禁用 Remote Vision 的 B 键 near clip toggle，避免 A/B 组合操作影响相机画面。

相关 Unity 修改记录见第 4 节。

### 1.7 使用命令

仿真 Dex1 遥控：

```bash
python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type dex1
```

如果通过数据采集 launcher 启动，会由 launcher 透传：

```bash
python gear_sonic/scripts/launch_data_collection.py \
  --sim \
  --hand-type dex1
```

---

## 2. `run_sim_loop` 的 MuJoCo 配置

### 2.1 `run_sim_loop.py` 增加 hand_type 传递

修改文件：

```text
gear_sonic/scripts/run_sim_loop.py
gear_sonic/utils/mujoco_sim/configs.py
```

`configs.py` 中：

- `BaseConfig` 增加：

```python
hand_type: Literal["dex3", "dex1"] = "dex3"
```

- `override_wbc_config()` 写入：

```python
"HAND_TYPE": config.hand_type
```

- 当 `hand_type == "dex1"` 且 `wbc_version == "sonic_model12"` 时，默认选择：

```text
gear_sonic/utils/mujoco_sim/wbc_configs/g1_29dof_sonic_dex1.yaml
```

`run_sim_loop.py` 中：

- RobotModel 实例化改为：

```python
robot_model = instantiate_g1_robot_model(hand_type=config.hand_type)
```

### 2.2 新增 Dex1 WBC/MuJoCo YAML

新增文件：

```text
gear_sonic/utils/mujoco_sim/wbc_configs/g1_29dof_sonic_dex1.yaml
```

关键配置：

```yaml
ROBOT_TYPE: 'g1_29dof'
HAND_TYPE: 'dex1'
ROBOT_SCENE: "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"

NUM_MOTORS: 29
NUM_JOINTS: 29
NUM_HAND_MOTORS: 2
NUM_HAND_JOINTS: 2
NUM_UPPER_BODY_JOINTS: 17

DEFAULT_HAND_MOTOR_ANGLES: [0.0245, 0.0245]
HAND_MOTOR_KP: [80.0, 80.0]
HAND_MOTOR_KD: [3.0, 3.0]
```

注意点：

- `NUM_MOTORS` / `NUM_JOINTS` 仍是 body 29。
- `NUM_HAND_MOTORS` / `NUM_HAND_JOINTS` 是每只 Dex1 手的 2 个 finger joints。
- MuJoCo actuator 总数是：

```text
29 body actuators + 2 left Dex1 + 2 right Dex1 = 33
```

所以 `motor_effort_limit_list` 需要从原来的 29 个 body limit 追加 4 个 Dex1 finger limit：

```yaml
motor_effort_limit_list:
  ...
  - 20.0
  - 20.0
  - 20.0
  - 20.0
```

### 2.3 RobotModel 支持 hand_type

修改文件：

```text
gear_sonic/data/robot_model/instantiation/g1.py
gear_sonic/data/robot_model/supplemental_info/g1/g1_supplemental_info.py
decoupled_wbc/control/robot_model/instantiation/g1.py
decoupled_wbc/control/robot_model/supplemental_info/g1/g1_supplemental_info.py
```

改动内容：

- `instantiate_g1_robot_model()` 增加参数：

```python
hand_type: Literal["dex3", "dex1"] = "dex3"
```

- URDF 根据手型选择：

```python
{
    "dex3": "g1_29dof_with_hand.urdf",
    "dex1": "g1_31dof_with_dex1.urdf",
}[hand_type]
```

- `G1SupplementalInfo` 中根据 hand_type 切换 actuated joints。

Dex1 分支：

```python
left_hand_actuated_joints = [
    "left_dex1_finger_joint_1",
    "left_dex1_finger_joint_2",
]
right_hand_actuated_joints = [
    "right_dex1_finger_joint_1",
    "right_dex1_finger_joint_2",
]
```

- Dex1 joint limits：

```python
"left_dex1_finger_joint_1": [-0.02, 0.0245],
"left_dex1_finger_joint_2": [-0.02, 0.0245],
"right_dex1_finger_joint_1": [-0.02, 0.0245],
"right_dex1_finger_joint_2": [-0.02, 0.0245],
```

- `joint_groups["left_hand"]` / `joint_groups["right_hand"]` 根据 hand_type 动态切换，避免 Dex3 和 Dex1 的手部关节混到同一个 group 中。

### 2.4 Dex1 模型资源和 scene

新增或补齐资源：

```text
decoupled_wbc/control/robot_model/model_data/g1/g1_31dof_with_dex1.urdf
decoupled_wbc/control/robot_model/model_data/g1/g1_31dof_with_dex1.xml
decoupled_wbc/control/robot_model/model_data/g1/scene_31dof_with_dex1.xml
decoupled_wbc/control/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml
decoupled_wbc/control/robot_model/model_data/g1/meshes_dex1/
```

`gear_sonic/data/robot_model/model_data/g1/` 下也使用 Dex1 XML 和 mesh 资源。

这一步解决的问题是：项目里同时存在 `gear_sonic` 和 `decoupled_wbc` 两套 RobotModel 资源路径。只改一边会导致某些入口可以启动，另一些入口找不到 Dex1 URDF/XML/mesh。

### 2.5 ATEC Task B small 场景改成 Dex1 版本

原 Dex3 场景：

```text
gear_sonic/data/robot_model/model_data/g1/scene_43dof_atec_task_b_dex3_small.xml
```

这个文件 include 的是 Dex3 机器人：

```xml
<include file="g1_29dof_with_hand.xml"/>
```

不能直接把 Dex1 配置指向这个 Dex3 scene，否则 MuJoCo 中仍然是 Dex3。解决方案是新建 Dex1 版本的同任务场景：

```text
gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml
```

关键修改：

```xml
<include file="g1_31dof_with_dex1.xml"/>
```

并保留原任务中的：

- ATEC 物体
- mustard bottle assets
- 地面
- 灯光
- 材质
- worldbody 中的 task objects

### 2.6 keyframe qpos 维度问题

Dex3 场景的 standing keyframe 是按 Dex3 机器人 qpos 维度写的。Dex1 scene 维度不同，直接复用会报 qpos size mismatch。

Dex1 ATEC small scene 的 qpos 结构：

```text
robot freejoint: 7
G1 body joints: 29
Dex1 hand joints: 4
3 个 mustard bottle freejoints: 3 * 7
总 qpos: 7 + 29 + 4 + 21 = 61
```

解决方案：

- 删除旧 Dex3 keyframe，或
- 重新生成 61 维 Dex1 keyframe。

当前验证中 Dex1 scene 能被 MuJoCo 正常加载：

```text
nq = 61
nv = 57
nu = 33
```

### 2.7 Dex1 XML 安装和渲染问题

遇到的问题：

- 机器人启动后悬空下掉，甚至 MuJoCo 出现 QACC 发散。
- Dex1 安装方向不对。
- 修正位置后手部附近出现“多余部件”。

解决方案：

- G1 主体沿用 Dex3 已稳定结构。
- 只替换 wrist 末端之后的 Dex1。
- 参考外部 G1 + Dex1 XML：

```text
/media/wp/新加卷1/yuelk_project/unitree_rl/unitree_ros/robots/g1_description/g1_29dof_mode_15_with_dex1_1.xml
```

- 补齐 Dex1 和 5010 wrist mesh。
- Dex1 base 挂载位置调整为：

```xml
<body name="left_wrist_yaw_link" pos="0.051 0 0">
  <body name="left_dex1_base_link" pos="0.0415 0 0">
```

右手同理。

- `dex1_col_1` / `dex1_col_2` 判断为 collision mesh，而不是视觉 mesh。MuJoCo 默认会渲染 geom，所以它们看起来像“多出来的零件”。
- 处理方式是把这些 collision mesh 设为不可见、无碰撞、无密度：

```xml
<geom
  type="mesh"
  contype="0"
  conaffinity="0"
  group="3"
  density="0"
  rgba="0 0 0 0"
  mesh="dex1_col_1" />
```

后续如果要真实夹取物体，不建议直接恢复原始 `dex1_col_*`，更合适的是给指爪单独添加 box/capsule/simple mesh collision。

### 2.8 MuJoCo joint 识别支持 Dex1

修改文件：

```text
gear_sonic/utils/mujoco_sim/base_sim.py
decoupled_wbc/control/envs/g1/sim/base_sim.py
```

原逻辑只识别：

```python
"left_hand"
"right_hand"
```

Dex1 关节名是：

```text
left_dex1_*
right_dex1_*
```

因此修改为：

```python
elif "left_hand" in name or "left_dex1" in name:
    self.left_hand_index.append(i)
elif "right_hand" in name or "right_dex1" in name:
    self.right_hand_index.append(i)
```

否则会导致：

```text
assert len(self.left_hand_index) == NUM_HAND_JOINTS
```

失败。

### 2.9 Unitree SDK bridge 支持 hand_type

修改文件：

```text
gear_sonic/utils/mujoco_sim/unitree_sdk2py_bridge.py
decoupled_wbc/control/envs/g1/sim/unitree_sdk2py_bridge.py
```

主要改动：

- 读取：

```python
self.hand_type = config.get("HAND_TYPE", "dex3")
```

- DDS topic 从硬编码 Dex3 改成：

```python
channel_prefix = f"rt/{self.hand_type}"

f"{channel_prefix}/left/state"
f"{channel_prefix}/right/state"
f"{channel_prefix}/left/cmd"
f"{channel_prefix}/right/cmd"
```

- Dex1 仿真额外订阅 Dex3 兼容 topic：

```python
rt/dex3/left/cmd
rt/dex3/right/cmd
```

这个兼容层非常关键：C++ deploy 当前仍通过 `Dex3Hands` 发布 `rt/dex3/*/cmd`，Dex1 仿真 bridge 通过兼容订阅读取前两维，就能让 C++ deploy 不改手部驱动也能控制仿真 Dex1。

- Dex1 command 会被 `_prepare_hand_cmd()` 限幅：

```python
q = clip(q, -0.02, 0.0245)
dq = 0
tau = 0
kp/kd 使用 HAND_MOTOR_KP / HAND_MOTOR_KD
```

### 2.10 Elastic band 和 reset 调整

Dex1 XML 调试时遇到机器人掉落和仿真初期发散问题，因此对 `DefaultEnv` 做了增强：

- `ElasticBand` 支持从 YAML 配置：
  - `ELASTIC_BAND_KP_POS`
  - `ELASTIC_BAND_KD_POS`
  - `ELASTIC_BAND_KP_ANG`
  - `ELASTIC_BAND_KD_ANG`
  - `ELASTIC_BAND_ATTACHED_LINK`
  - `ELASTIC_BAND_MAX_FORCE`
  - `ELASTIC_BAND_MAX_TORQUE`
- Dex1 YAML 默认把弹性带挂到 `torso_link`，并用较温和参数防止无 policy 短时启动时直接掉落。
- `reset()` 优先使用 keyframe：

```python
if self.mj_model.nkey > 0:
    mujoco.mj_resetDataKeyframe(self.mj_model, self.mj_data, 0)
else:
    mujoco.mj_resetData(self.mj_model, self.mj_data)
mujoco.mj_forward(...)
```

### 2.11 启动和验证

启动 Dex1 仿真：

```bash
python gear_sonic/scripts/run_sim_loop.py \
  --hand-type dex1
```

无界面短时验证：

```bash
timeout 8s .venv_sim/bin/python gear_sonic/scripts/run_sim_loop.py \
  --hand-type dex1 \
  --no-enable-onscreen
```

MuJoCo XML 静态验证：

```bash
.venv_sim/bin/python -c "
import mujoco
p='gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml'
m=mujoco.MjModel.from_xml_path(p)
print('loaded', 'nq', m.nq, 'nv', m.nv, 'nu', m.nu, 'ngeom', m.ngeom)
"
```

预期：

```text
loaded nq 61 nv 57 nu 33
```

---

## 3. C++ deploy

### 3.1 当前 C++ deploy 的事实边界

C++ deploy 代码主要位于：

```text
gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/
```

当前 C++ deploy 原生手部驱动仍是 Dex3：

```text
gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/dex3_hands.hpp
```

`Dex3Hands` 管理：

- 每只手 7 motors。
- DDS topic：
  - `rt/dex3/left/cmd`
  - `rt/dex3/right/cmd`
  - `rt/dex3/left/state`
  - `rt/dex3/right/state`

C++ 中许多接口仍明确写死 7 维手部数组：

```cpp
std::array<double, 7> left_hand_joint_buffer_;
std::array<double, 7> right_hand_joint_buffer_;
std::array<double, 7> last_left_hand_action;
std::array<double, 7> last_right_hand_action;
```

`PlannerMessage` 中也是：

```cpp
std::optional<std::array<double, 7>> left_hand_joints;
std::optional<std::array<double, 7>> right_hand_joints;
```

所以目前“Dex1 支持 C++ deploy”的方式是兼容式支持，而不是完整替换 C++ 手部 driver。

### 3.2 为什么 C++ 不直接改成 2 维

如果直接把 C++ deploy 的 hand array 改成 2 维，会影响：

- ZMQ packed message 解码。
- `InputInterface::GetHandPose()`。
- `ZMQManager` / `ZMQEndpointInterface`。
- `StateLogger`。
- `OutputInterface` / `ZMQOutputHandler` / ROS2 output。
- 数据采集 exporter 对手部 state/action 的字段读取。

这些路径原本围绕 Dex3 7 维设计。为了快速跑通 Dex1 仿真，当前采用：

```text
VR/PICO Dex1 2维命令
  -> pad 成 7维 left_hand_joints/right_hand_joints
  -> C++ deploy 按 Dex3 7维处理并发布 rt/dex3/*/cmd
  -> Python MuJoCo bridge 在 HAND_TYPE=dex1 时兼容订阅 rt/dex3/*/cmd
  -> 只取前2维并限幅到 Dex1 range
  -> 驱动 MuJoCo Dex1 finger joints
```

### 3.3 ZMQManager planner 输入和 Dex1 的关系

C++ 的 `ZMQManager` 负责接收 PICO manager 发布的 planner topic。

PICO manager 在 Dex1 模式下仍发送：

```text
left_hand_joints: float[7]
right_hand_joints: float[7]
```

其中：

```text
index 0, 1 -> Dex1 finger joint targets
index 2..6 -> 0 padding
```

C++ `ZMQManager` 不需要知道这是 Dex1，它只负责：

- 解码 7 维 hand joints。
- 设置 `has_hand_joints_`。
- `GetHandPose()` 返回 7 维数组。
- 主控制循环中调用 `dex3_hands_.setAllJointsCommand(...)`。

### 3.4 C++ 输出和数据采集字段仍保持 7 维

`ZMQOutputHandler` 和 `OutputInterface` 当前发布：

```text
left_hand_q
left_hand_dq
right_hand_q
right_hand_dq
last_left_hand_action
last_right_hand_action
left_hand_q_measured
right_hand_q_measured
```

这些字段仍按 7 维描述。

Dex1 仿真时的含义：

- 前两维代表 Dex1 finger joints。
- 后五维是兼容 padding，通常为 0 或无效占位。

这样做的好处是：

- 数据采集、可视化、状态订阅不用同时大改。
- Dex3 原路径不受影响。

代价是：

- 数据集中手部维度仍可能是 7，Dex1 真正有效的是前 2 维。
- 后处理或训练时需要知道 `hand_type=dex1`，只取前两维或在 schema 中明确其含义。

### 3.5 C++ deploy 与仿真 Dex1 的关键兼容点

关键兼容点不在 C++，而在 Python MuJoCo bridge：

```text
gear_sonic/utils/mujoco_sim/unitree_sdk2py_bridge.py
decoupled_wbc/control/envs/g1/sim/unitree_sdk2py_bridge.py
```

当 `HAND_TYPE == "dex1"`：

- 正常订阅：
  - `rt/dex1/left/cmd`
  - `rt/dex1/right/cmd`
- 同时兼容订阅：
  - `rt/dex3/left/cmd`
  - `rt/dex3/right/cmd`

所以 C++ deploy 即使还在发布 Dex3 topic，Dex1 MuJoCo sim 也能收到手部动作。

### 3.6 当前真实机 Dex1 deploy 的风险

当前代码没有完整新增：

```text
Dex1Hands / dex1_hands.hpp
```

也没有在 C++ deploy 中确认真实 Dex1 的 DDS topic、mode、增益和状态消息格式。

因此当前结论：

- Dex1 仿真链路已通过兼容层支持。
- 如果是真实 G1 + Dex1 硬件，不建议直接认为 C++ deploy 已完整支持。
- 真实机需要确认 Unitree Dex1 DDS topic 是否为：
  - `rt/dex1/left/cmd`
  - `rt/dex1/right/cmd`
  - `rt/dex1/left/state`
  - `rt/dex1/right/state`
- 需要新增或泛化 C++ hand driver：
  - `Dex3Hands` -> `HandDriver` 接口
  - `Dex3Hands`
  - `Dex1Hands`
- `Dex1Hands` 应按 2 DOF 发送命令，并使用 Dex1 的安全限幅、保守 kp/kd、上电 hold pose。

### 3.7 deploy 启动建议

仿真数据采集或遥控时，通过 launcher 启动：

```bash
python gear_sonic/scripts/launch_data_collection.py \
  --sim \
  --hand-type dex1
```

手动启动时，需要保证三侧一致：

```bash
# MuJoCo sim
python gear_sonic/scripts/run_sim_loop.py \
  --hand-type dex1 \
  --enable-image-publish \
  --enable-offscreen

# PICO manager
python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type dex1

# C++ deploy
gear_sonic_deploy/deploy.sh sim --input-type zmq_manager ...
```

重点：C++ deploy 不感知 `hand_type=dex1`，Dex1 仿真兼容由 MuJoCo bridge 完成。

---

## 4. 相机导出到 PICO

### 4.1 背景问题

原来仿真相机可以通过 PC 上的 OpenCV viewer 查看：

```bash
python gear_sonic/scripts/run_camera_viewer.py \
  --camera-host localhost \
  --camera-port 5555
```

但遥操作时操作者戴着 PICO，需要直接在 PICO 内看到仿真相机画面，尤其是：

```text
ego_view
left_wrist
right_wrist
```

目标布局：

```text
        ego_view
left_wrist    right_wrist
```

### 4.2 Dex1 仿真自动发布 wrist camera

修改文件：

```text
gear_sonic/utils/mujoco_sim/base_sim.py
```

当启用 image publish 时，默认有：

```python
"ego_view": {"mjcf_name": "head_camera"}
```

Dex1 模式下额外加入：

```python
if self.config.get("HAND_TYPE") == "dex1":
    self.camera_configs.update({
        "left_wrist": {"mjcf_name": "left_wrist_camera"},
        "right_wrist": {"mjcf_name": "right_wrist_camera"},
    })
```

原因：

- Dex1 夹爪任务更依赖近手视觉。
- 真实数据采集最终也希望 ego + wrist 多视角。
- PICO 遥控时需要在头显中看到 wrist 画面，而不是只看 PC viewer。

启动仿真相机发布：

```bash
python gear_sonic/scripts/run_sim_loop.py \
  --hand-type dex1 \
  --enable-image-publish \
  --enable-offscreen \
  --camera-port 5555
```

验证：

```bash
python gear_sonic/scripts/run_camera_viewer.py \
  --camera-host localhost \
  --camera-port 5555
```

应能看到：

```text
ego_view
left_wrist
right_wrist
```

### 4.3 路线 A：HTTP JPEG bridge

新增文件：

```text
gear_sonic/scripts/run_pico_camera_bridge.py
tools/pico_camera_test_apk/SonicCameraPreview.cs
docs/source/tutorials/pico_camera_test_apk.md
```

功能：

- PC 端从 SONIC composed camera ZMQ 读取图像。
- 拼接或选择相机。
- 以 HTTP JPEG endpoint 暴露最新帧：

```text
http://<PC-IP>:8088/latest.jpg
http://<PC-IP>:8088/status.json
```

启动：

```bash
source .venv_data_collection/bin/activate

python gear_sonic/scripts/run_pico_camera_bridge.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --http-port 8088
```

PICO 测试 APK 中用 Unity `RawImage` 周期性拉取 `latest.jpg`。

优点：

- 改动小。
- 适合快速验证网络、PICO 能否看到相机图像。
- 不依赖 XRoboToolkit 原生视频 sender 协议。

缺点：

- JPEG 轮询，延迟和帧率有限。
- 10-20 FPS 比较现实。
- 不适合作为长期低延迟遥操作视觉方案。

### 4.4 路线 B：XRoboToolkit Remote Vision 原生 sender

新增文件：

```text
gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py
```

功能：

- 模拟 XRoboToolkit ZEDMINI sender。
- 监听 PICO Remote Vision 的 `OPEN_CAMERA` 控制请求。
- 从 SONIC sim camera ZMQ 读取 `ego_view` / `left_wrist` / `right_wrist`。
- 拼成目标布局。
- 使用 PyAV/libx264 编码 H.264。
- 按 XRoboToolkit TCP length-prefixed H.264 格式发给 PICO。

启动：

```bash
source .venv_data_collection/bin/activate

python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579
```

PICO 中：

```text
Remote Vision -> ZEDMINI -> Listen -> 输入 PC 局域网 IP
```

注意：PICO 里不能输入 `localhost` 或 `0.0.0.0`。`localhost` 是 PICO 自己，`0.0.0.0` 只是 PC 监听地址。

### 4.5 Remote Vision render_mode 问题

问题：

- PICO 端可能在不同 `render_mode` 下把同一视频解释成 mono、side-by-side 或 stereo。
- 表现为画面被裁剪、重复成 6 个画面，或 A/B 按键后布局变化。

sender 中提供：

```bash
--stereo-mode auto
--duplicate-render-modes <mode-list>
```

默认不复制画面：

```text
--stereo-mode auto
--duplicate-render-modes ""
```

如果终端出现：

```text
OPEN_CAMERA ... render_mode=2
```

并确认该 mode 需要 side-by-side 补偿，则重启 sender：

```bash
python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579 \
  --duplicate-render-modes 2
```

### 4.6 Unity XRoboToolkit 测试 APK 修改

Unity 工程在外部目录：

```text
/media/wp/新加卷1/yuelk_project/ATEC/XRoboToolkit-Unity-Client
```

做过的修改：

1. 禁用 Remote Vision 中 B 键切 near clip。

文件：

```text
Assets/Scripts/Li/toggle-objects-script.cs
```

新增：

```csharp
[SerializeField] private bool allowBButtonClipToggle = false;
```

并在 `Update()` 开头返回：

```csharp
if (!allowBButtonClipToggle) return;
```

2. 固定 Remote Vision 请求 render mode。

文件：

```text
Assets/Scripts/UI/UICameraCtrl.cs
```

固定：

```csharp
private const int FixedRemoteVisionRenderMode = 2;
```

3. 修改包名和应用名，避免覆盖官方原版。

```text
App name: XRoboToolkit SONIC
Package:  com.xrobotoolkit.client.sonic
Version:  1.1.2
Code:     2
```

4. 调大 Remote Vision 显示区域。

文件：

```text
Assets/StreamingAssets/video_source.yml
```

从：

```yaml
RawImageRectSize: "600x168.75"
```

改为：

```yaml
RawImageRectSize: "900x253.125"
```

### 4.7 PICO 相机常见问题

#### 只有 ego，没有 wrist

原因：

- 仿真没有以 Dex1 模式启动。
- Dex1 wrist camera 是 `HAND_TYPE == "dex1"` 时自动加入的。

解决：

```bash
python gear_sonic/scripts/run_sim_loop.py \
  --hand-type dex1 \
  --enable-image-publish \
  --enable-offscreen
```

#### PICO 显示 6 个画面

原因：

- sender 复制了 side-by-side。
- PICO 又把整体当 mono 显示。

解决：

- 默认使用 `--stereo-mode auto`。
- 不要随意传 `--stereo-mode duplicate`。
- 必要时只对特定 render mode 设置 `--duplicate-render-modes`。

#### A+B 后画面布局变化

原因：

- Unity 端 B 键 near clip 切换。
- PICO render mode 改变。

解决：

- 使用测试版 APK 禁用 B 键裁剪切换。
- 遥控 mode 切换改用 A+Y。
- 根据 sender 日志中的 `render_mode` 决定是否补偿。

#### 页面尺寸没变大

原因：

- Android app 可能优先读取 persistent data 中旧的 `video_source.yml`。

解决：

```bash
adb uninstall com.xrobotoolkit.client.sonic
adb install <new-apk>
```

---

## 5. 数据采集

### 5.1 数据采集链路

数据采集由以下组件组成：

```text
C++ deploy
  -> ZMQ state/debug: g1_debug
  -> ZMQ config: robot_config

PICO manager
  -> ZMQ pose/planner/manager_state

Camera server / MuJoCo camera publisher
  -> ZMQ camera frames: ego_view, left_wrist, right_wrist

run_data_exporter.py
  -> LeRobot dataset
```

仿真 Dex1 数据采集时，Camera server 不需要跑在真实机器人上，MuJoCo sim 会发布 camera frames。

真实机器人数据采集时，camera server 运行在机器人计算机上，例如 Jetson Orin。

### 5.2 launcher 增加 hand_type

修改文件：

```text
gear_sonic/scripts/launch_data_collection.py
```

新增配置：

```python
hand_type: Literal["dex3", "dex1"] = "dex3"
```

仿真 pane 启动 `run_sim_loop.py` 时透传：

```python
--hand-type {config.hand_type}
```

PICO manager pane 启动时也透传：

```python
--hand-type {config.hand_type}
```

这样一条命令即可保证：

- MuJoCo scene 是 Dex1。
- PICO hand IK 是 Dex1。
- Wrist cameras 会自动发布。

启动示例：

```bash
python gear_sonic/scripts/launch_data_collection.py \
  --sim \
  --hand-type dex1 \
  --record-wrist-cameras
```

### 5.3 wrist camera 数据集字段

数据采集文档中增加 wrist camera 说明：

```text
docs/source/tutorials/data_collection.md
```

相关参数：

```bash
--record-wrist-cameras
```

开启后数据集中会保存：

```text
observation.images.ego_view
observation.images.left_wrist
observation.images.right_wrist
```

Dex1 仿真中，只要：

```bash
--hand-type dex1
--enable-image-publish
--enable-offscreen
```

sim 端就会发布 `left_wrist` / `right_wrist`，exporter 再通过 `--record-wrist-cameras` 记录。

### 5.4 exporter 读取 robot_config

`run_data_exporter.py` 启动时会通过：

```text
gear_sonic/utils/data_collection/zmq_state_subscriber.py
```

订阅 C++ deploy 的：

```text
robot_config
```

用途：

- 写入 LeRobot dataset 的 `info.json` / `script_config`。
- 记录 policy/model/obs config/deploy 参数。
- 数据复现时知道当时 deploy 运行的配置。

注意：当前 C++ `robot_config` 里未必包含 `hand_type=dex1`，因为 C++ deploy 本身没有完整 hand_type 参数。launcher 会把 exporter 的 `script_config` 合并：

```python
script_config={**robot_config, "record_wrist_cameras": config.record_wrist_cameras}
```

建议后续补充：

```text
hand_type: dex1
effective_hand_dof: 2
hand_zmq_dim: 7
```

否则后处理数据时，只看 C++ robot_config 可能不知道 hand 数据前两维才是 Dex1 有效维度。

### 5.5 exporter 读取 PICO hand/SMPL 信息

`run_data_exporter.py` 订阅 PICO manager 的：

```text
pose
planner
manager_state
```

其中：

- `pose` / `planner` 里包含：
  - `left_hand_joints`
  - `right_hand_joints`
  - `smpl_pose`
  - `smpl_joints`
  - wrist joints
- `manager_state` 里包含：
  - 当前 stream mode
  - `toggle_data_collection`
  - `toggle_data_abort`

Dex1 时：

- `left_hand_joints` / `right_hand_joints` 仍是 7 维兼容数组。
- 前两维是 Dex1 finger targets。
- 后五维是 padding。

### 5.6 PICO 控制数据采集开关

数据采集控制通过 `manager_state` topic 实现：

```text
Left Grip + A -> toggle recording
Left Grip + B -> abort/discard current episode
```

`run_data_exporter.py` 里会处理：

```python
toggle_data_collection
toggle_data_abort
```

这样操作者不需要摘下 PICO 去键盘上按键。

### 5.7 数据集中 Dex1 hand 字段的解释

当前为了兼容 C++ deploy 和 exporter，Dex1 hand 数据仍可能以 Dex3 7 维字段出现：

```text
teleop.left_hand_joints
teleop.right_hand_joints
observation.state.left_hand
observation.state.right_hand
action.left_hand
action.right_hand
```

Dex1 语义：

```text
index 0 -> dex1_finger_joint_1
index 1 -> dex1_finger_joint_2
index 2..6 -> padding / unused
```

训练或后处理时需要注意：

- 如果训练 Dex1 策略，应只使用前 2 维，或把 7 维压成 Dex1 schema。
- 如果保持 7 维，则必须在 embodiment/config 中明确后 5 维无效。
- 如果要和 Dex3 数据混训，必须显式区分 `hand_type`，不能只靠字段名。

### 5.8 数据采集常见问题

#### `record-wrist-cameras` 开启但没有 wrist 视频

原因：

- sim 没有 Dex1 模式启动。
- camera viewer 里本身没有 `left_wrist` / `right_wrist`。

解决：

```bash
python gear_sonic/scripts/run_camera_viewer.py \
  --camera-host localhost \
  --camera-port 5555
```

先确认 camera stream 中有：

```text
left_wrist
right_wrist
```

没有的话，检查：

```bash
--hand-type dex1
--enable-image-publish
--enable-offscreen
```

#### 数据里手部维度还是 7

这是当前兼容方案的预期行为，不是错误。

原因：

- C++ deploy 和 exporter schema 仍兼容 Dex3 7 维。
- Dex1 有效值在前两维。

解决：

- 后处理时裁剪前两维。
- 或后续新增 Dex1 dataset schema。

#### exporter 等不到 robot_config

原因：

- C++ deploy 没启动。
- ZMQ port/host 不一致。
- C++ output 没开 ZMQ。

解决：

- 检查 C++ deploy 是否发布 `robot_config`。
- 默认 state ZMQ port 是 `5557`。
- exporter 参数：

```bash
--state-zmq-host localhost
--state-zmq-port 5557
```

---

## 6. 当前已解决的问题列表

### 6.1 Dex1 模型无法进入原 Dex3 scene

问题：

- 原 ATEC Task B small scene include Dex3 机器人。

解决：

- 新建 Dex1 scene，include `g1_31dof_with_dex1.xml`。

### 6.2 qpos size mismatch

问题：

- Dex3 keyframe 维度和 Dex1 scene 不一致。

解决：

- 删除旧 keyframe 或写 61 维 Dex1 keyframe。

### 6.3 Dex1 hand joints 不被 MuJoCo 识别

问题：

- 原代码只搜 `"left_hand"` / `"right_hand"`。

解决：

- 增加 `"left_dex1"` / `"right_dex1"` 识别。

### 6.4 手部 DDS topic 硬编码 Dex3

问题：

- 仿真 bridge 只使用 `rt/dex3/*`。

解决：

- 根据 `HAND_TYPE` 使用 `rt/{hand_type}/*`。
- Dex1 仿真额外订阅 `rt/dex3/*` 做 C++ deploy 兼容。

### 6.5 Dex1 IK 不能复用 Dex3 IK

问题：

- Dex3 是 7 DOF 灵巧手。
- Dex1 是 2 个 slide joints 的夹爪。

解决：

- 新增 thumb-to-fingertip distance 到 gripper q 的 Dex1 IK。

### 6.6 PICO 相机只能在 PC 看

问题：

- 原相机 viewer 是 PC OpenCV 窗口。

解决：

- 增加 HTTP JPEG bridge 快速验证。
- 增加 XRoboToolkit Remote Vision H.264 sender 用于 PICO 原生显示。

### 6.7 PICO 按键影响 Remote Vision

问题：

- B 键可能同时改变相机 near clip / render mode。

解决：

- PICO manager 改为 A+Y 切换 planner mode。
- Unity 测试 APK 禁用 B 键裁剪切换。
- sender 增加 render mode 补偿参数。

### 6.8 数据采集需要同步 hand_type

问题：

- 手动启动多个组件时容易出现 sim 是 Dex1，PICO 仍是 Dex3，或相反。

解决：

- `launch_data_collection.py` 新增 `--hand-type`，同时传给 sim 和 PICO manager。

---

## 7. 仍需注意和后续建议

### 7.1 C++ 真实 Dex1 driver 尚未完整泛化

当前 C++ deploy 对 Dex1 的支持主要依赖仿真 bridge 兼容 Dex3 topic。真实 Dex1 硬件上建议新增：

```text
Dex1Hands
```

并确认真实 DDS topic、消息格式、mode、kp/kd、安全限幅。

### 7.2 数据 schema 需要明确 Dex1 语义

当前为了兼容，Dex1 hand 数据仍走 7 维字段。建议在数据集 metadata 中写入：

```text
hand_type = dex1
effective_hand_dof = 2
hand_storage_dim = 7
valid_hand_indices = [0, 1]
```

### 7.3 Dex1 collision 仍需后续完善

当前为了稳定启动和解决多余 mesh 显示，`dex1_col_*` 被隐藏并关闭碰撞。若要做真实夹取仿真，应增加简化 collision geom，而不是直接恢复原 collision mesh。

### 7.4 `gear_sonic` 和 `decoupled_wbc` 模型资源仍有双份维护成本

当前两套目录都需要同步 Dex1 URDF/XML/mesh。长期建议统一 RobotModel 资源路径，减少漂移。

---

## 8. 推荐的一键仿真数据采集流程

```bash
python gear_sonic/scripts/launch_data_collection.py \
  --sim \
  --hand-type dex1 \
  --record-wrist-cameras
```

如果需要 PICO Remote Vision：

```bash
source .venv_data_collection/bin/activate

python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579
```

PICO 中选择：

```text
Remote Vision -> ZEDMINI -> Listen -> 输入 PC IP
```

确认项：

- `run_sim_loop.py` 使用 `--hand-type dex1`。
- PICO manager 使用 `--hand-type dex1`。
- camera viewer 能看到 `ego_view`、`left_wrist`、`right_wrist`。
- Dex1 debug log 中 `zmq_L` / `zmq_R` 前两维在 `[-0.02, 0.0245]` 范围内。
- 数据集如果记录 7 维 hand joints，后处理时只取前两维作为 Dex1 有效动作/状态。
