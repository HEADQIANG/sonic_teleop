# G1 末端执行器切换方案：Dex3 -> Dex1

## 结论

方案可行，但不能把 Dex1 当成一个简单的 `ROBOT_TYPE=g1_31dof` 开关处理。当前代码库里，G1 身体控制仍然是 29 个 body motors，Dex1 只应该作为手部末端执行器替换 Dex3。

推荐实现方式：

- `ROBOT_TYPE` 保持 `g1_29dof`，避免破坏 body lowcmd、WBC policy 和已有 29 DOF 控制链路。
- 新增 `HAND_TYPE: dex1`，用于选择 URDF/MJCF、DDS topic、手部 IK 和手部状态维度。
- Dex1 上层控制可以暴露为 1 个“有效开合量”，但底层物理关节是每只手 2 个 slide joints，配置和 DDS/仿真应按 2 个 hand motors/joints 处理。
- 先跑通仿真链路，再接真实机。真实 Dex1 DDS topic、mode、增益必须实机确认后再定。

## 当前事实

### 已有资源

`gear_sonic/data/robot_model/model_data/g1/` 下已有 Dex1 模型资源：

- `g1_31dof_with_dex1.urdf`
- `g1_31dof_with_dex1.xml`
- `scene_31dof_with_dex1.xml`
- `meshes_dex1/`

Dex1 每只手有 2 个物理滑动关节：

- `left_dex1_finger_joint_1`
- `left_dex1_finger_joint_2`
- `right_dex1_finger_joint_1`
- `right_dex1_finger_joint_2`

关节范围是 `[-0.02, 0.0245]`。两个 finger joint 的 axis 相反，因此相同正向 q 通常表示两指向外打开；捏合映射方向需要仿真/实机验证。

### 当前代码硬约束

当前代码不是单一路径：

- `gear_sonic/data/robot_model/...` 有一套 `RobotModel`
- `decoupled_wbc/control/robot_model/...` 也有一套 `RobotModel`
- 仿真入口 `decoupled_wbc/control/main/teleop/run_sim_loop.py` 使用 `decoupled_wbc.control.robot_model.instantiation.g1`
- `decoupled_wbc/control/robot_model/model_data/g1/` 目前没有 Dex1 URDF/XML/mesh 资源

现有手部链路默认全是 Dex3：

- 手部 DDS topic 硬编码为 `rt/dex3/left/*`、`rt/dex3/right/*`
- `HandCommandSender` 固定 7 DOF
- `HandStateProcessor` 固定 7 DOF
- `G1ThreeFingerHand` 固定观测/动作 shape 为 7
- MuJoCo sim 里通过 `"left_hand"` / `"right_hand"` 字符串识别手部关节，无法识别 `left_dex1_*`

## 目标设计

### 配置语义

不要使用：

```yaml
ROBOT_TYPE: "g1_31dof"
NUM_HAND_MOTORS: 1
NUM_HAND_JOINTS: 1
```

推荐使用：

```yaml
ROBOT_TYPE: "g1_29dof"
HAND_TYPE: "dex1"
ROBOT_SCENE: "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"

NUM_MOTORS: 29
NUM_JOINTS: 29
NUM_HAND_MOTORS: 2
NUM_HAND_JOINTS: 2
NUM_UPPER_BODY_JOINTS: 17
```

解释：

- `ROBOT_TYPE` 表示 body lowcmd/WBC 机器人类型，仍是 G1 29 DOF。
- `HAND_TYPE` 表示末端执行器类型，可选 `dex3` / `dex1`。
- Dex1 每只手只有 1 个有效开合自由度，但有 2 个物理 finger joints，所以底层配置用 2。

## 实施方案

### 阶段 0：模型资源对齐

`gear_sonic` 已有 Dex1 资源，但 `decoupled_wbc` 侧没有。二选一：

1. 推荐短期方案：把 Dex1 资源复制到 `decoupled_wbc/control/robot_model/model_data/g1/`，保持两套模型目录一致。
2. 长期方案：统一 `RobotModel` 资源路径，减少 `gear_sonic` 和 `decoupled_wbc` 双份模型漂移。

需要补齐：

- `decoupled_wbc/control/robot_model/model_data/g1/g1_31dof_with_dex1.urdf`
- `decoupled_wbc/control/robot_model/model_data/g1/g1_31dof_with_dex1.xml`
- `decoupled_wbc/control/robot_model/model_data/g1/scene_31dof_with_dex1.xml`
- Dex1 meshes 相关目录或引用路径

### 阶段 1：RobotModel 支持 `hand_type`

需要同时修改两处：

- `gear_sonic/data/robot_model/instantiation/g1.py`
- `decoupled_wbc/control/robot_model/instantiation/g1.py`

新增参数：

```python
def instantiate_g1_robot_model(
    waist_location: Literal["lower_body", "upper_body", "lower_and_upper_body"] = "lower_body",
    high_elbow_pose: bool = False,
    hand_type: Literal["dex3", "dex1"] = "dex3",
):
    ...
```

URDF 选择逻辑：

```python
urdf_filename = {
    "dex3": "g1_29dof_with_hand.urdf",
    "dex1": "g1_31dof_with_dex1.urdf",
}[hand_type]
```

并把 `hand_type` 传给 `G1SupplementalInfo`。

### 阶段 2：SupplementalInfo 支持 Dex1 关节

需要同时修改两处：

- `gear_sonic/data/robot_model/supplemental_info/g1/g1_supplemental_info.py`
- `decoupled_wbc/control/robot_model/supplemental_info/g1/g1_supplemental_info.py`

Dex1 分支：

```python
if hand_type == "dex1":
    name = "G1_G1Dex1"
    left_hand_actuated_joints = [
        "left_dex1_finger_joint_1",
        "left_dex1_finger_joint_2",
    ]
    right_hand_actuated_joints = [
        "right_dex1_finger_joint_1",
        "right_dex1_finger_joint_2",
    ]
else:
    name = "G1_G1ThreeFinger"
    ...
```

`joint_limits` 中新增 Dex1 limits：

```python
"left_dex1_finger_joint_1": [-0.02, 0.0245],
"left_dex1_finger_joint_2": [-0.02, 0.0245],
"right_dex1_finger_joint_1": [-0.02, 0.0245],
"right_dex1_finger_joint_2": [-0.02, 0.0245],
```

`joint_groups["left_hand"]` / `joint_groups["right_hand"]` 需要按 `hand_type` 动态设置。不要把 Dex3 和 Dex1 手部关节同时放进去，否则 `RobotModel` 会按错误维度组装 whole-body q。

### 阶段 3：新增 Dex1 WBC/MuJoCo 配置

新建：

- `gear_sonic/utils/mujoco_sim/wbc_configs/g1_29dof_sonic_dex1.yaml`
- 如需要 decoupled 入口，也新建 `decoupled_wbc/control/main/teleop/configs/g1_29dof_gear_wbc_dex1.yaml`

基于现有 `g1_29dof_sonic_model12.yaml` / `g1_29dof_gear_wbc.yaml` 复制，关键修改：

```yaml
ROBOT_TYPE: "g1_29dof"
HAND_TYPE: "dex1"
ROBOT_SCENE: "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"

NUM_MOTORS: 29
NUM_JOINTS: 29
NUM_HAND_MOTORS: 2
NUM_HAND_JOINTS: 2
NUM_UPPER_BODY_JOINTS: 17
```

`motor_effort_limit_list` 的长度必须等于 MuJoCo actuator/ctrl 数量。Dex1 scene 是 body 29 + left hand 2 + right hand 2，共 33 个 actuator；如果当前 torque limit 只覆盖 body，需要追加 4 个 Dex1 limit，例如：

```yaml
motor_effort_limit_list:
  # 原 29 个 body limits
  # ...
  # Dex1 fingers
  - 20.0
  - 20.0
  - 20.0
  - 20.0
```

### 阶段 3.5：在 ATEC Task B small 场景下运行 Dex1

用户希望 Dex1 机器人仍然运行在现有 Dex3 场景：

```text
gear_sonic/data/robot_model/model_data/g1/scene_43dof_atec_task_b_dex3_small.xml
```

这个需求可行，但不要直接把 Dex1 配置指向这个文件。该文件第 2 行 include 的是 Dex3 机器人：

```xml
<include file="g1_29dof_with_hand.xml"/>
```

如果直接加载它，MuJoCo 里仍然是 Dex3 机器人，不会变成 Dex1。正确做法是新建一个 Dex1 版本的同场景文件，例如：

```text
gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml
```

做法：

1. 复制 `scene_43dof_atec_task_b_dex3_small.xml` 为 `scene_31dof_atec_task_b_dex1_small.xml`。
2. 修改 `<mujoco model="...">` 名称，便于区分。
3. 把 include 从 Dex3 机器人改成 Dex1 机器人：

```xml
<mujoco model="g1_dex1_atec_task_b_small">
  <include file="g1_31dof_with_dex1.xml"/>
  ...
</mujoco>
```

4. 保留原场景中的 ATEC 物体、垃圾桶、地面、灯光、材质和 mustard mesh asset。也就是保留这些内容：

```xml
<statistic .../>
<visual>...</visual>
<asset>...</asset>
<worldbody>...</worldbody>
<default>...</default>
```

5. 必须修改或删除旧 `<keyframe>`。旧 Dex3 场景的 `standing` keyframe 按 43 DOF 手部机器人写 qpos，Dex1 机器人 qpos 维度不同，直接复用会报 qpos size mismatch。

Dex1 ATEC small 场景的 qpos 结构是：

```text
robot freejoint: 7
G1 body joints: 29
Dex1 hand joints: 4
3 个 mustard bottle freejoints: 3 * 7
总 qpos 长度: 7 + 29 + 4 + 21 = 61
```

可以先删除 `<keyframe>`，让仿真用默认 qpos；如果需要保留 standing keyframe，则使用 61 维 qpos。示例：

```xml
<keyframe>
  <key name="standing"
       qpos="
       0 0 0.75 1 0 0 0
       0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0
       0.72 -0.14 0.098 1 0 0 0
       0.72 0 0.098 1 0 0 0
       0.72 0.14 0.098 1 0 0 0"/>
</keyframe>
```

注意：上面 robot 部分是 `7 + 33` 维，其中 33 = 29 body joints + 4 Dex1 joints。若后续修改 Dex1 XML 增减关节，必须重新生成 keyframe。

推荐用 MuJoCo 校验新 scene：

```bash
python - <<'PY'
import mujoco

path = "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"
m = mujoco.MjModel.from_xml_path(path)
print("nq", m.nq, "nv", m.nv, "nu", m.nu)
for i in range(m.njnt):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
    if name and "dex1" in name:
        print(i, name)
for body_name in [
    "object_01_mustard_bottle",
    "object_02_mustard_bottle",
    "object_03_mustard_bottle",
]:
    print(body_name, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body_name))
PY
```

预期：

- `nq` 是 61
- 能看到 4 个 `*_dex1_finger_joint_*`
- 3 个 mustard bottle body id 都不是 `-1`
- `nu` 是 33，即 29 body actuators + 4 Dex1 finger actuators

Dex1 YAML 中 `ROBOT_SCENE` 应指向新文件：

```yaml
ROBOT_SCENE: "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"
```

如果 `decoupled_wbc` 入口使用自己的模型目录，也需要同步创建：

```text
decoupled_wbc/control/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml
```

并确保它 include 的 `g1_31dof_with_dex1.xml` 和 Dex1 meshes 在同一套资源路径下可用。

### 阶段 4：仿真 hand joint 识别支持 Dex1

修改：

- `gear_sonic/utils/mujoco_sim/base_sim.py`
- `decoupled_wbc/control/envs/g1/sim/base_sim.py`

当前逻辑只识别：

```python
elif "left_hand" in name:
    self.left_hand_index.append(i)
elif "right_hand" in name:
    self.right_hand_index.append(i)
```

需要改为兼容 Dex1：

```python
elif "left_hand" in name or "left_dex1" in name:
    self.left_hand_index.append(i)
elif "right_hand" in name or "right_dex1" in name:
    self.right_hand_index.append(i)
```

否则 Dex1 scene 中 `left_dex1_finger_joint_*` 不会被统计，`assert len(self.left_hand_index) == NUM_HAND_JOINTS` 会失败。

### 阶段 5：DDS bridge 支持 `HAND_TYPE`

需要修改两处：

- `gear_sonic/utils/mujoco_sim/unitree_sdk2py_bridge.py`
- `decoupled_wbc/control/envs/g1/sim/unitree_sdk2py_bridge.py`

读取配置：

```python
self.hand_type = config.get("HAND_TYPE", "dex3")
channel_prefix = f"rt/{self.hand_type}"
```

把硬编码 topic：

```python
"rt/dex3/left/state"
"rt/dex3/right/state"
"rt/dex3/left/cmd"
"rt/dex3/right/cmd"
```

改成：

```python
f"{channel_prefix}/left/state"
f"{channel_prefix}/right/state"
f"{channel_prefix}/left/cmd"
f"{channel_prefix}/right/cmd"
```

注意：

- 仿真里 `rt/dex1/*` 可以这样定义。
- 真实机上 Dex1 是否使用 `rt/dex1/left/cmd`、`rt/dex1/right/cmd` 需要 Unitree 实机/SDK 确认。不能只凭推断直接上真实机。

### 阶段 6：手部命令/状态类支持 Dex1

修改：

- `decoupled_wbc/control/envs/g1/utils/command_sender.py`
- `decoupled_wbc/control/envs/g1/utils/state_processor.py`
- `decoupled_wbc/control/envs/g1/g1_hand.py`

`HandCommandSender` 增加 `hand_type`：

```python
class HandCommandSender:
    def __init__(self, is_left: bool = True, hand_type: str = "dex3"):
        self.hand_type = hand_type
        side = "left" if is_left else "right"
        self.cmd_pub = ChannelPublisher(f"rt/{hand_type}/{side}/cmd", HandCmd_)
        self.hand_dof = 7 if hand_type == "dex3" else 2
```

Dex1 可以接受 1 维有效开合量，并展开为 2 个物理关节：

```python
def send_command(self, cmd: np.ndarray):
    if self.hand_type == "dex1" and len(cmd) == 1:
        cmd = np.array([cmd[0], cmd[0]])

    for i in range(self.hand_dof):
        ...
```

Dex1 增益初始建议保守，不要直接上很硬的增益：

```python
if hand_type == "dex1":
    self.kp = [20.0, 20.0]
    self.kd = [1.0, 1.0]
else:
    self.kp = [1.0] * 7
    self.kd = [0.2] * 7
```

`HandStateProcessor` 同样新增 `hand_type`，Dex1 `num_dof=2`。

`G1ThreeFingerHand` 建议重命名/泛化为 `G1Hand`，并根据 `hand_type` 设置：

```python
self.hand_dof = 7 if hand_type == "dex3" else 2
self.hand_q_offset = np.zeros(self.hand_dof)
```

`observe()` 中的 shape 不再固定 `(1, 28)`，而是：

```python
expected_dim = self.hand_dof * 4
assert hand_state.shape == (1, expected_dim)
```

Dex1 不要复用 Dex3 的 `calibrate_hand()` 逻辑。Dex3 校准会转动 thumb/root 关节，Dex1 是 prismatic gripper，不适用。Dex1 初期可以跳过校准或实现独立的开合零点校准。

### 阶段 7：Dex1 手势 IK

新增：

- `gear_sonic/utils/teleop/solver/hand/g1_dex1_gripper_ik_solver.py`
- 如 decoupled teleop 入口需要，也新增 `decoupled_wbc/control/teleop/solver/hand/g1_dex1_gripper_ik_solver.py`

核心原则：

- 输入：VR hand tracking 的 25 个手部点。
- 输出：1 个有效 gripper command，范围仍限制到 Dex1 joint range。
- `HandCommandSender` 再把 1 个 command 展开成 2 个物理 finger joints。

推荐先实现带低通滤波的 thumb-index 距离映射：

```python
class G1Dex1GripperInverseKinematicsSolver(Solver):
    def __init__(self, side: str) -> None:
        self.side = "L" if side.lower() == "left" else "R"
        self.open_q = 0.0245
        self.close_q = -0.02
        self.open_dist = 0.10
        self.close_dist = 0.025
        self.alpha = 0.35
        self.filtered_q = self.open_q

    def register_robot(self, robot):
        pass

    def __call__(self, finger_data) -> np.ndarray:
        fingertips = finger_data["position"]
        positions = np.array([finger[:3, 3] for finger in fingertips])
        positions = np.reshape(positions, (-1, 3))

        thumb_tip = positions[4]
        index_tip = positions[9]
        dist = np.linalg.norm(thumb_tip - index_tip)

        # dist >= open_dist -> open, dist <= close_dist -> close
        ratio = np.clip(
            (dist - self.close_dist) / (self.open_dist - self.close_dist),
            0.0,
            1.0,
        )
        q = self.close_q + ratio * (self.open_q - self.close_q)

        self.filtered_q = self.alpha * q + (1.0 - self.alpha) * self.filtered_q
        return np.array([self.filtered_q])
```

如果仿真发现方向反了，只需要交换 `open_q` 和 `close_q`，不要改 DDS/仿真结构。

### 阶段 8：PICO/VR 服务增加 hand_type

修改：

- `gear_sonic/scripts/pico_manager_thread_server.py`

新增 Dex1 solver import：

```python
try:
    from gear_sonic.utils.teleop.solver.hand.g1_dex1_gripper_ik_solver import (
        G1Dex1GripperInverseKinematicsSolver,
    )
except ImportError:
    G1Dex1GripperInverseKinematicsSolver = None
```

初始化函数改为：

```python
def init_hand_ik_solvers(hand_type: str = "dex3"):
    if hand_type == "dex1":
        if G1Dex1GripperInverseKinematicsSolver is None:
            raise ImportError("Dex1 hand IK solver not available")
        return (
            G1Dex1GripperInverseKinematicsSolver(side="left"),
            G1Dex1GripperInverseKinematicsSolver(side="right"),
        )

    if G1GripperInverseKinematicsSolver is not None:
        return (
            G1GripperInverseKinematicsSolver(side="left"),
            G1GripperInverseKinematicsSolver(side="right"),
        )
    return None, None
```

命令行增加：

```python
parser.add_argument(
    "--hand-type",
    default=os.environ.get("G1_HAND_TYPE", "dex3"),
    choices=["dex3", "dex1"],
)
```

### 阶段 9：入口配置传递

修改：

- `decoupled_wbc/control/main/teleop/configs/configs.py`
- `decoupled_wbc/control/envs/g1/g1_env.py`
- `decoupled_wbc/control/main/teleop/run_sim_loop.py`

`BaseConfig` 增加：

```python
hand_type: Literal["dex3", "dex1"] = "dex3"
```

`override_wbc_config()` 写入：

```python
"HAND_TYPE": config.hand_type,
```

实例化 robot model 时传入：

```python
robot_model = instantiate_g1_robot_model(
    high_elbow_pose=config.high_elbow_pose,
    hand_type=wbc_config.get("HAND_TYPE", "dex3"),
)
```

`G1Env` 创建 hands 时：

```python
self.hand_type = config.get("HAND_TYPE", "dex3")
self._hands.left = G1Hand(is_left=True, hand_type=self.hand_type)
self._hands.right = G1Hand(is_left=False, hand_type=self.hand_type)
```

## 验证计划

### 1. 静态模型验证

```bash
python - <<'PY'
from gear_sonic.data.robot_model.instantiation.g1 import instantiate_g1_robot_model
robot = instantiate_g1_robot_model(hand_type="dex1")
print(robot.num_dofs)
print(robot.supplemental_info.left_hand_actuated_joints)
print(robot.supplemental_info.right_hand_actuated_joints)
PY
```

预期：

- hand joints 是 `*_dex1_finger_joint_1/2`
- 左右手各 2 个 actuated joints

同样要测 `decoupled_wbc.control.robot_model.instantiation.g1`。

### 2. MuJoCo scene 验证

```bash
python - <<'PY'
import mujoco
m = mujoco.MjModel.from_xml_path(
    "gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml"
)
print("nq", m.nq, "njnt", m.njnt, "nu", m.nu)
for i in range(m.njnt):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
    if name and "dex1" in name:
        print(i, name)
PY
```

预期：

- `nq` 是 61
- 能列出 4 个 dex1 finger joints
- actuator 总数与 `motor_effort_limit_list` 长度匹配

### 3. 仿真 bridge 验证

用 Dex1 YAML 启动 sim：

```bash
python decoupled_wbc/control/main/teleop/run_sim_loop.py \
  --wbc-yaml-path decoupled_wbc/control/main/teleop/configs/g1_29dof_gear_wbc_dex1.yaml \
  --hand-type dex1
```

检查：

- 不触发 hand joint assert
- DDS bridge 创建 `rt/dex1/left/state`、`rt/dex1/right/state`、`rt/dex1/left/cmd`、`rt/dex1/right/cmd`
- 给左右手发送 `[open_q]` / `[close_q]` 时，仿真夹爪方向符合预期

### 4. VR 手势验证

```bash
python gear_sonic/scripts/pico_manager_thread_server.py --hand-type dex1
```

检查：

- 张手 -> open_q
- 拇指食指捏合 -> close_q
- 抖动可接受
- 如果方向反，交换 Dex1 IK solver 中的 `open_q` / `close_q`

### 5. 真实机前检查

真实机前必须确认：

- Dex1 真实 DDS topic 名称
- `HandCmd_` 是否仍适用于 Dex1
- motor index 0/1 是否对应两个 finger joints
- `make_hand_mode(i)` 是否仍适用于 Dex1
- 安全增益和行程限制

建议真实机首次测试只发送很小幅度、低增益、单手、悬空无接触命令。

## 风险点

1. Dex1 DDS topic 不一定是 `rt/dex1/*`。仿真可以这样定义，真实机必须确认。
2. Dex1 开合方向可能与直觉相反。两个 slide joints 轴相反，建议把方向判断留在 IK solver 的 `open_q/close_q` 中处理。
3. `ROBOT_TYPE=g1_31dof` 会破坏现有 body 控制兼容性。不要这么改。
4. `NUM_HAND_MOTORS=1` 会和 MuJoCo 物理关节数量不一致。底层应使用 2，上层才是 1 个有效开合量。
5. `G1ThreeFingerHand.calibrate_hand()` 不适用于 Dex1。Dex1 初期应跳过校准。

## 推荐实施顺序

1. 复制/统一 Dex1 模型资源到 `decoupled_wbc` 侧。
2. 两套 `instantiate_g1_robot_model()` 和 `G1SupplementalInfo` 支持 `hand_type`。
3. 新建 Dex1 版 ATEC small scene：`scene_31dof_atec_task_b_dex1_small.xml`。
4. 新增 Dex1 YAML，保持 `ROBOT_TYPE=g1_29dof`，设置 `HAND_TYPE=dex1`、`NUM_HAND_MOTORS=2`，并把 `ROBOT_SCENE` 指向 Dex1 版 ATEC small scene。
5. 修改 MuJoCo hand joint 识别，兼容 `left_dex1` / `right_dex1`。
6. 修改 sim bridge DDS topic，支持 `HAND_TYPE`。
7. 泛化 `HandCommandSender` / `HandStateProcessor` / `G1Hand`。
8. 新增 Dex1 hand IK solver，并接入 PICO server。
9. 先仿真验证开合方向、topic、shape。
10. 最后做真实机小幅度安全测试。

## 最终判断

这条路线可行，且代码改动量中等。关键不是“把 G1 改成 31 DOF robot type”，而是“保持 29 DOF body 控制不变，把 hand subsystem 从 Dex3 的 7+7 joints 替换为 Dex1 的 2+2 joints，并在上层用 1 个有效 gripper command 表达开合”。
