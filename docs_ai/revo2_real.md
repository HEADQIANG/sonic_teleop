# ReoV2 真机接入计划：G1 无末端执行器 + 两只强脑 ReoV2 基础版灵巧手

本文记录在当前 SONIC 项目中接入两只强脑科技 ReoV2 基础版灵巧手，并在真实 G1 机器人上进行遥操作的可执行计划。

核心目标是：

```text
PICO 遥操作
  -> SONIC / C++ deploy 控制 G1 29DOF 身体
  -> 独立 Python bridge 通过 RS485/Modbus 控制两只 ReoV2 灵巧手开合
```

重要结论先放在前面：

- ReoV2 不走 Unitree Dex3/Dex1 DDS 手部 topic。
- ReoV2 不作为 `ROBOT_TYPE=g1_31dof` 接入。
- G1 身体控制仍保持现有 `g1_29dof` SONIC/C++ deploy 链路。
- ReoV2 第一版只做安全、稳定、可真机验证的开合抓取，不做逐指手势 retargeting。
- 第一版建议采用独立 Python sidecar bridge，而不是直接大改 C++ `Dex3Hands`。

官方依据：

- Revo 2 基础版支持 485/CAN FD。
- 默认左手 ID 通常为 `126`，右手 ID 通常为 `127`。
- Revo 2 有 6 个主动关节。
- Python SDK 位置控制使用 6 维手指位置，范围通常为 `0` 张开、`1000` 闭合。

参考文档：

- https://www.brainco-hz.com/docs/revolimb-hand-dev/en/revo2/parameters.html
- https://www.brainco-hz.com/docs/revolimb-hand/en/revo2/python_sdk.html

---

## 1. 当前项目与硬件状态

### 1.1 现有项目事实

当前仓库中，和手部相关的已知事实如下：

- `gear_sonic/scripts/pico_manager_thread_server.py`
  - 当前只支持 `--hand-type dex3` / `--hand-type dex1`。
  - PICO trigger/grip 当前会被转成 `left_hand_joints` / `right_hand_joints`。
  - ZMQ 消息使用 `pose` / `planner` / `command` / `manager_state` 这些 topic。

- `gear_sonic/scripts/launch_data_collection.py`
  - 当前 `hand_type` 类型只允许 `dex3` / `dex1`。
  - 目前不会启动 ReoV2 bridge。

- `gear_sonic/scripts/run_data_exporter.py`
  - 已经能从 PICO manager 的 `pose` / `planner` 消息里读取：
    - `left_hand_joints`
    - `right_hand_joints`
  - 当前默认手部字段长度是 7 维，兼容 Dex3/Dex1 的 padding 方案。

- `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/dex3_hands.hpp`
  - C++ deploy 中的手部驱动固定为 `Dex3Hands`。
  - DDS topic 固定为：
    - `rt/dex3/left/cmd`
    - `rt/dex3/right/cmd`
    - `rt/dex3/left/state`
    - `rt/dex3/right/state`
  - 内部手部数组固定为 7 维。

因此，ReoV2 不应该直接复用 `Dex3Hands`。第一版应该绕开 Unitree 手部 DDS，单独通过 BrainCo SDK 控制 ReoV2。

### 1.2 当前硬件事实

当前硬件状态：

- 有一台 G1 机器人。
- G1 当前没有末端执行器。
- 有两只 ReoV2 基础版灵巧手。
- 两只 ReoV2 尚未安装到 G1 手腕。
- 计划优先使用 RS485/Modbus 通信。

---

## 2. 总体架构

### 2.1 G1 身体控制链路

G1 身体保持现有 SONIC 链路：

```text
PICO body tracking
  -> pico_manager_thread_server.py
  -> ZMQ pose / planner / command
  -> gear_sonic_deploy C++ deploy
  -> Unitree lowcmd
  -> G1 29DOF body motors
```

真实 G1 启动仍使用：

```bash
cd gear_sonic_deploy
./deploy.sh --input-type zmq_manager real
```

这条链路中不要因为 ReoV2 接入而修改：

- `ROBOT_TYPE`
- 身体关节数量
- 身体关节限位
- 身体力矩限制
- 碰撞检测逻辑
- 急停逻辑
- C++ deploy 的低层 body lowcmd 输出

### 2.2 ReoV2 手部控制链路

ReoV2 使用独立 Python bridge：

```text
PICO trigger / grip
  -> pico_manager_thread_server.py --hand-type reov2
  -> ZMQ left_hand_joints / right_hand_joints
  -> run_reov2_hand_bridge.py
  -> BrainCo Python SDK / libstark
  -> RS485/Modbus
  -> left ReoV2 / right ReoV2
```

第一版 ReoV2 bridge 的目标：

- 订阅 PICO manager 的 ZMQ 输出。
- 解析 `pose` / `planner` 中的手部字段。
- 将 7 维兼容 hand joints 中的前 6 维解释为 ReoV2 归一化手指命令。
- 将归一化命令映射到 ReoV2 SDK 的 `0..1000` 位置命令。
- 加入限幅、滤波、速率限制和超时保护。
- 支持 `--dry-run`，方便不上真手先验证 PICO 输入。

### 2.3 为什么不直接改 C++ `Dex3Hands`

短期不直接改 C++ 的原因：

- C++ deploy 当前大量接口假设手部是 Dex3 7 维。
- ReoV2 不使用 Unitree `HandCmd_` / `HandState_` DDS topic。
- 直接改 C++ 会影响：
  - `InputInterface::GetHandPose()`
  - `ZMQManager`
  - `Dex3Hands`
  - `StateLogger`
  - `OutputInterface`
  - ROS2/ZMQ 输出
  - 数据采集字段
- 真实机器人身体控制风险更高，不应在第一版为了手部接入大改身体 deploy。

因此第一版采用 Python sidecar，先把 ReoV2 真机控制跑通。后续如果需要更强实时性，再设计 C++ `HandDriver` 抽象和 `ReoV2Hands`。

---

## 3. 接口约定

### 3.1 PICO manager 新增 hand type

新增：

```bash
python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type reov2
```

需要将 CLI choices 从：

```python
choices=["dex3", "dex1"]
```

扩展为：

```python
choices=["dex3", "dex1", "reov2"]
```

### 3.2 ZMQ 手部字段

继续使用现有字段名，避免影响 C++ deploy 和 exporter：

```text
left_hand_joints:  float32[7]
right_hand_joints: float32[7]
```

ReoV2 模式下约定：

```text
index 0 -> thumb
index 1 -> thumb_aux
index 2 -> index
index 3 -> middle
index 4 -> ring
index 5 -> pinky
index 6 -> padding, fixed 0.0
```

数值语义：

```text
0.0 -> fully open
1.0 -> requested close
```

注意：这里的 `1.0` 不是直接等于 ReoV2 SDK 的 `1000`，最终是否允许满闭合由 bridge 的 `--max-close-ratio` 决定。

### 3.3 ReoV2 默认位置映射

第一版默认：

```python
OPEN_POSE = [0, 0, 0, 0, 0, 0]
CLOSE_PROFILE = [500, 500, 800, 800, 800, 800]
```

实际发送：

```python
target = OPEN_POSE + normalized_cmd * max_close_ratio * CLOSE_PROFILE
```

其中：

- `normalized_cmd` 来自 PICO，范围 `[0.0, 1.0]`。
- `max_close_ratio` 默认 `0.6`。
- 首次真机上手建议使用 `0.3`。

示例：

```text
normalized_cmd = [1, 1, 1, 1, 1, 1]
max_close_ratio = 0.3

target = [150, 150, 240, 240, 240, 240]
```

这样即使 PICO trigger 拉满，第一次上机也不会直接满力闭合。

### 3.4 ReoV2 bridge CLI

新增脚本：

```text
gear_sonic/scripts/run_reov2_hand_bridge.py
```

建议 CLI：

```bash
python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --baudrate 460800 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.6 \
  --lost-policy open
```

参数说明：

```text
--serial-port
  RS485 转 USB 串口，例如 /dev/ttyUSB0。

--baudrate
  串口波特率，默认 460800。实际值以 BrainCo SDK 要求为准。

--left-id
  左手设备 ID，默认 126。

--right-id
  右手设备 ID，默认 127。

--max-close-ratio
  最大闭合比例，默认 0.6。首次上机建议 0.3。

--dry-run
  只解析 ZMQ 并打印目标命令，不连接、不写 ReoV2 硬件。

--lost-policy open|hold
  超时未收到新手部命令时的处理策略，默认 open。

--command-timeout
  超时时间，默认 0.3 秒。

--rate-limit-hz
  发送到 ReoV2 的最大频率，例如 30 Hz。
```

---

## 4. 实施步骤

### 阶段 0：文档落地

目标：先把本计划写入：

```text
docs_ai/revo2_real.md
```

该文档必须明确：

- ReoV2 不走 Dex1。
- ReoV2 不走 Unitree Dex3 DDS。
- ReoV2 由独立 RS485 bridge 控制。
- 第一版只做开合抓取。
- G1 身体安全逻辑不改。

### 阶段 1：ReoV2 台架准备

在 ReoV2 上 G1 之前，先做台架验证。

硬件准备：

1. 两只 ReoV2 分别固定在桌面夹具或测试支架上。
2. 准备独立供电，供电能力按 BrainCo 官方要求配置。
3. 串联或并联到同一 RS485 总线，确认 A/B 接线正确。
4. 确认控制电脑、RS485 适配器、电源地参考按官方要求处理。
5. 确认左右手 ID：
   - 左手默认 `126`
   - 右手默认 `127`
   - 如果实际不是默认 ID，记录并通过 CLI 覆盖。

安全要求：

- 台架测试时手指附近不要放硬物。
- 第一次通电时不要让手指夹住线缆。
- 不要在未知 ID 或未知波特率下循环发送写命令。

### 阶段 2：BrainCo SDK 验证

目标：确认 Python 环境能控制 ReoV2。

建议步骤：

1. 在 `.venv_teleop` 或单独环境中安装 BrainCo Python SDK / `libstark`。
2. 编写或运行官方最小示例：
   - 打开串口。
   - 扫描设备。
   - 分别读取左手和右手信息。
   - 读取当前手指位置。
3. 只对单只手发送非常小的动作：

```text
open:       [0, 0, 0, 0, 0, 0]
small close:[50, 50, 80, 80, 80, 80]
open:       [0, 0, 0, 0, 0, 0]
```

验收标准：

- 左右手 ID 能被稳定识别。
- 单只手小幅动作方向正确。
- 无异常震动、无通信掉线、无 SDK 报错。

### 阶段 3：PICO manager 支持 `reov2`

修改文件：

```text
gear_sonic/scripts/pico_manager_thread_server.py
```

改动点：

1. CLI 增加 `reov2`：

```python
choices=["dex3", "dex1", "reov2"]
```

2. 新增 ReoV2 hand mapper。

推荐第一版不要写成复杂 IK，而是简单抓取比例：

```python
def _reov2_grasp_from_trigger(trigger: float, grip: float) -> np.ndarray:
    ratio = np.clip(max(trigger, grip), 0.0, 1.0)
    return np.array([ratio, ratio, ratio, ratio, ratio, ratio], dtype=np.float32)
```

3. `_hand_joints_for_zmq()` 增加 ReoV2 分支：

```python
if hand_type == "reov2":
    padded = np.zeros(7, dtype=np.float32)
    padded[: min(6, hand_joints.size)] = hand_joints[:6]
    return padded
```

4. `compute_hand_joints_from_inputs()` 或调用层增加 ReoV2 分支：

```python
if hand_type == "reov2":
    left = _reov2_grasp_from_trigger(left_trigger, left_grip)
    right = _reov2_grasp_from_trigger(right_trigger, right_grip)
```

5. 增加调试日志：

```text
[ReoV2HandDebug] LT=... RT=... L=[...] R=[...] expected range 0=open 1=close
```

验收标准：

- 运行 `--hand-type reov2` 不报错。
- PICO 左 trigger 控制 `left_hand_joints[0:6]`。
- PICO 右 trigger 控制 `right_hand_joints[0:6]`。
- `left_hand_joints/right_hand_joints` 仍是 7 维。

### 阶段 4：新增 ReoV2 bridge

新增文件：

```text
gear_sonic/scripts/run_reov2_hand_bridge.py
```

核心功能：

1. 创建 ZMQ SUB，连接：

```text
tcp://localhost:5556
```

2. 订阅：

```text
pose
planner
command
manager_state
```

其中第一版主要使用：

- `pose`
- `planner`

`command` / `manager_state` 可用于观察 start/stop/OFF 状态，后续扩展安全策略。

3. 解析现有 wire format：

```text
[topic][1280-byte JSON header][binary payload]
```

可以复用 `run_data_exporter.py` 中 `unpack_pose_message()` 的逻辑，或复制成 bridge 内部小函数，避免引入 exporter 依赖。

4. 从消息中读取：

```text
left_hand_joints
right_hand_joints
```

5. 取前 6 维并限幅：

```python
cmd = np.clip(cmd[:6], 0.0, 1.0)
```

6. 映射到 SDK 位置：

```python
target = np.asarray(close_profile) * cmd * max_close_ratio
target = np.clip(target, 0, 1000).astype(int)
```

7. 加入一阶低通滤波：

```python
filtered = alpha * target + (1 - alpha) * previous
```

建议：

- 闭合 `alpha=0.5`
- 张开 `alpha=0.3`

8. 加入发送频率限制：

```text
rate-limit-hz: 30
```

9. 加入超时策略：

```text
command-timeout: 0.3s
lost-policy: open
```

如果超过 0.3 秒没有收到新手部命令：

- `open`：发送 `[0, 0, 0, 0, 0, 0]`
- `hold`：保持最后一次已发送目标，但不要继续更新闭合

第一版默认使用 `open`。

### 阶段 5：ReoV2 bridge 的 SDK 封装

建议在 `run_reov2_hand_bridge.py` 中做一层轻量封装：

```python
class ReoV2Client:
    def __init__(self, serial_port, baudrate, left_id, right_id, dry_run):
        ...

    def connect(self):
        ...

    def read_info(self):
        ...

    def set_left_positions(self, positions: list[int]):
        ...

    def set_right_positions(self, positions: list[int]):
        ...

    def open_both(self):
        ...

    def close(self):
        ...
```

第一版要支持 `--dry-run`，即使没有 SDK 也能测试 ZMQ：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py --dry-run
```

SDK 导入策略：

```python
try:
    import libstark
except ImportError:
    libstark = None
```

如果不是 `--dry-run` 且 SDK 不存在，则报清晰错误：

```text
BrainCo SDK/libstark is not installed. Use --dry-run for ZMQ testing or install SDK first.
```

由于 BrainCo SDK 实际 API 名称可能和文档示例版本有关，第一版实现时要把 SDK 调用集中在 `ReoV2Client` 内，后续只需要改这一处。

### 阶段 6：数据采集兼容

第一版不大改 exporter。

当前 exporter 已经能记录：

```text
teleop.left_hand_joints
teleop.right_hand_joints
```

ReoV2 模式下解释为：

```text
index 0..5 -> ReoV2 normalized finger command
index 6    -> padding
```

需要补充：

1. 启动参数和 metadata 中标注：

```yaml
hand_type: reov2
hand_command_format: reov2_normalized_6d_plus_padding
```

2. 后处理或训练读取时：

```python
reov2_cmd = teleop.left_hand_joints[:6]
```

3. 不要把 ReoV2 数据误当成 Dex3 7DOF 数据。

4. 不修改训练随机种子、日志记录、模型存档功能，保证原配置兼容。

### 阶段 7：launcher 集成

首轮建议先手动多终端验证，避免 tmux 同时拉起太多未知变量。

稳定后再改：

```text
gear_sonic/scripts/launch_data_collection.py
```

计划改动：

1. 扩展类型：

```python
hand_type: Literal["dex3", "dex1", "reov2"] = "dex3"
```

2. 新增参数：

```python
reov2_bridge: bool = False
reov2_serial_port: str = "/dev/ttyUSB0"
reov2_baudrate: int = 460800
reov2_left_id: int = 126
reov2_right_id: int = 127
reov2_max_close_ratio: float = 0.6
reov2_lost_policy: Literal["open", "hold"] = "open"
reov2_dry_run: bool = False
```

3. 如果：

```python
config.hand_type == "reov2" and config.reov2_bridge
```

则在 tmux 中新增一个 pane 或新 window 启动：

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --baudrate 460800 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.6
```

注意：launcher 集成必须在手动验证稳定后再做。

### 阶段 8：机械安装

ReoV2 未上 G1 前，不要急着做全身遥操作。

机械安装检查：

1. 设计 G1 wrist 到 ReoV2 的转接法兰。
2. 确认左右手安装方向：
   - 左手手掌方向
   - 右手手掌方向
   - 手指闭合方向
3. 确认 wrist roll/pitch/yaw 运动时：
   - ReoV2 不碰撞前臂
   - ReoV2 不碰撞身体
   - 线缆不被拉扯
   - 线缆不会卷入手指
4. 确认 ReoV2 重量对腕部负载的影响。
5. 首次上机时，ReoV2 bridge 不启动，只让 G1 站立并做手腕小幅动作。

安全限制：

- 不修改 G1 关节限位。
- 不修改 G1 力矩限制。
- 不关闭碰撞检测。
- 不绕过急停。

如后续需要仿真 ReoV2，再单独建立 ReoV2 URDF/MJCF；不要把 Dex1 XML 当成 ReoV2 使用。

---

## 5. 真机联调顺序

### 5.1 只测 ReoV2 台架

目标：确认手本身可控。

命令示例：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --dry-run
```

真手小幅测试：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.2
```

动作顺序：

```text
open -> 20% close -> open
```

验收：

- 左右手动作方向正确。
- 无抖动。
- 无掉线。
- 超时后能张开或保持安全状态。

### 5.2 PICO + bridge dry-run

启动 PICO manager：

```bash
.venv_teleop/bin/python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type reov2
```

启动 bridge dry-run：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --dry-run
```

检查：

- 左 trigger 改变 left target。
- 右 trigger 改变 right target。
- 松开 trigger 后回到 open。
- `A+B+X+Y` 进入 OFF 后 bridge 不继续发送旧闭合命令。

### 5.3 G1 不装手跑遥操作

目标：确认原 G1 身体链路独立正常。

```bash
cd gear_sonic_deploy
./deploy.sh --input-type zmq_manager real
```

另一个终端：

```bash
.venv_teleop/bin/python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type reov2
```

此时 ReoV2 bridge 可以 dry-run，不接真手。

验收：

- G1 能正常进入 planner。
- G1 能正常进入 pose。
- 键盘 `O` 能急停。
- PICO `A+B+X+Y` 能停止遥操作。

### 5.4 G1 装手但 ReoV2 不动

目标：检查机械安全。

步骤：

1. 安装两只 ReoV2。
2. 不启动 ReoV2 bridge。
3. G1 站立。
4. 只做小幅手腕动作。

检查：

- 手腕动作不会碰撞。
- 线缆不会被拉扯。
- 手部重量不会导致异常姿态。

### 5.5 G1 装手 + ReoV2 低闭合比例

启动 ReoV2 bridge：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.3 \
  --lost-policy open
```

测试顺序：

1. G1 站立不动。
2. 左手空抓。
3. 右手空抓。
4. 双手空抓。
5. 小幅手腕动作 + 空抓。
6. 轻物体抓取。

任何异常立即停止：

- 线缆拉扯
- 手指卡住
- 手指抖动
- 通信报错
- G1 姿态异常
- operator 不确定当前模式

---

## 6. 验证命令

### 6.1 文档检查

```bash
sed -n '1,240p' docs_ai/revo2_real.md
```

### 6.2 Python 语法检查

实现代码后运行：

```bash
.venv_teleop/bin/python -m py_compile gear_sonic/scripts/pico_manager_thread_server.py
.venv_teleop/bin/python -m py_compile gear_sonic/scripts/run_reov2_hand_bridge.py
```

### 6.3 PICO dry-run

```bash
.venv_teleop/bin/python gear_sonic/scripts/pico_manager_thread_server.py \
  --manager \
  --hand-type reov2
```

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --dry-run
```

### 6.4 真机 G1 身体

```bash
cd gear_sonic_deploy
./deploy.sh --input-type zmq_manager real
```

### 6.5 ReoV2 真手

首次建议：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.3 \
  --lost-policy open
```

稳定后再逐步提高：

```bash
.venv_teleop/bin/python gear_sonic/scripts/run_reov2_hand_bridge.py \
  --serial-port /dev/ttyUSB0 \
  --left-id 126 \
  --right-id 127 \
  --max-close-ratio 0.6 \
  --lost-policy open
```

---

## 7. 安全验收

必须满足以下条件，才允许进入真实抓取：

1. 键盘 `O` 仍能停止 G1 控制。
2. PICO `A+B+X+Y` 仍能让遥操作进入 OFF。
3. ReoV2 bridge 超过 0.3 秒收不到新手部命令时，不继续发送旧闭合命令。
4. ReoV2 bridge 进程退出前尽量发送 open 或进入安全状态。
5. SDK 报错时不继续循环写旧命令。
6. 首次上机 `--max-close-ratio` 不超过 `0.3`。
7. 空载稳定后才允许提高到 `0.6`。
8. 线缆、腕部、手指、支架没有碰撞或拉扯风险。
9. 操作员能清楚区分当前是：
   - OFF
   - PLANNER
   - POSE
   - VR_3PT
10. 现场必须有人负责键盘急停。

---

## 8. 后续增强方向

第一版跑通后，可以考虑：

1. 增加 ReoV2 真实位置反馈记录。
2. 在 data exporter 中加入：

```text
teleop.reov2.left_target
teleop.reov2.right_target
teleop.reov2.left_measured
teleop.reov2.right_measured
```

3. 增加 `hand_type: reov2` 到 C++ `robot_config` 或 exporter metadata。
4. 增加 ROS2 bridge，用于统一外部系统监控。
5. 抽象 C++ `HandDriver`：

```text
HandDriver
  Dex3Hands
  ReoV2Hands
```

6. 建立 ReoV2 URDF/MJCF，用于仿真和视觉规划。
7. 从开合抓取扩展到预设手势。
8. 最后再考虑逐指 retargeting。

---

## 9. 明确不做的事情

第一版不做：

- 不把 ReoV2 当 Dex1。
- 不把 ReoV2 当 Unitree Dex3。
- 不直接改 G1 `ROBOT_TYPE`。
- 不改 G1 身体关节数量。
- 不关闭 G1 关节限位。
- 不关闭 G1 力矩限制。
- 不关闭碰撞检测。
- 不绕过急停。
- 不做逐指复杂 IK。
- 不在未台架验证前直接装到 G1 上做抓取。

---

## 10. 默认假设

- 使用 RS485/Modbus，不使用 CAN FD。
- 两只 ReoV2 默认 ID 为左 `126`、右 `127`。
- 如果实物 ID 不一致，通过 CLI 覆盖，不在代码里写死。
- 第一版只做开合抓取。
- BrainCo SDK 由本机环境安装，不直接拷入仓库。
- C++ deploy 暂不改 `Dex3Hands`，避免影响 G1 身体真机控制稳定性。
