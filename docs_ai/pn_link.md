# PN-Link SDK -> SONIC ZMQ v3 遥操作实施计划

本文只保留 PN-Link SDK 这一条链路，不再以 PN Studio / Axis Studio BVH Broadcast 作为主线。

目标链路：

```text
Noitom / PN-Link 动捕设备
  -> PN-Link SDK mocapapi_python
  -> MCPAvatar.get_joints()
  -> gear_sonic/scripts/pnlink_zmq_bridge.py
  -> SONIC ZMQ Protocol v3, topic=pose
  -> gear_sonic_deploy --input-type zmq
  -> MuJoCo 仿真
  -> G1 真机低幅动作验证
```

核心结论：PN-Link SDK 能拿到 `MCPAvatar joints`，SONIC 侧已经支持 `pose` topic 的 ZMQ v3 外部流；真正缺的是一个可靠 bridge，把 PN-Link 的局部人体骨架数据转换成 SONIC v3 需要的 24 点全局 SMPL-like 姿态和 29 维 wrist joint 字段。

当前最新现象：ZMQ v3 链路已经能驱动机器人，手臂姿态大致正确，但操作者站立时机器人腿部高度明显偏低，甚至被仿真判定为摔倒。这个现象说明通信、topic、上肢左右映射大体已经通过；主要问题应收敛到 lower-body/root-height 语义，而不是继续大范围调整全身坐标系或机器人控制参数。

## 数据转化流程总览

PN-Link 发出的原始数据不能直接进入 SONIC 控制端。它需要先从 SDK 事件数据变成稳定的人体骨架树，再从局部关节姿态变成全局人体姿态，最后打包成 SONIC ZMQ v3 约定的 `pose` topic。

```mermaid
mindmap
  root((PN-Link 数据到 SONIC pose))
    采集层
      PN-Link 设备
        惯性动捕数据
        UDP 到本机 SDK
      mocapapi_python
        MCPApplication
        AvatarUpdated 事件
      MCPAvatar get_joints
        joint name
        joint tag
        parent tag
        local position
        local rotation wxyz
    骨架层
      PNLinkSkeletonBuilder
        建 parent tree
        缓存 children
        输出 mapping report
      PNLinkForwardKinematics
        输入局部 position 和 quaternion
        parent 递推
        输出 PN-Link frame 全局 position 和 quaternion
    坐标层
      单位转换
        默认 cm 到 m
        unit_scale 等于 0.01
      轴变换
        默认 zxy
        axis-sign 校正左右前后上下
        yaw-offset 后续校准
    SONIC 姿态层
      PNLinkToSmplLikeMapper
        PN-Link joints 映射到 24 点
        缺失 toe/collar 做 estimated 标记
        输出 body_poses_np 24x7
      SonicV3PoseBuilder
        全局 quaternion 反算局部 axis-angle
        生成 smpl_pose
        生成 smpl_joints
        生成 body_quat_w
        生成 joint_pos 和 joint_vel
        生成 frame_index
    通信层
      ZmqPosePublisher
        pack_pose_message version 3
        topic 等于 pose
        PUB tcp 5556
      gear_sonic_deploy
        SUB pose
        校验字段和 shape
        进入 streamed motion
    验证层
      dry-run
        打印 joints
        检查 NaN Inf
      MuJoCo
        检查左右和方向
        检查急停
      真机低幅
        只在前置验证通过后执行
```

### PN-Link 原始数据到 SONIC v3 的详细流水线

下面这张图描述的是数据本身如何一步步变形。左侧是 PN-Link SDK 能拿到的原始关节数据，右侧是 SONIC v3 `pose` topic 可以直接消费的数据字段。

```mermaid
flowchart TD
  A["PN-Link 设备原始动作数据<br/>由 SDK 通过 UDP 接收"] --> B["MCPApplication 事件循环<br/>收到 AvatarUpdated"]
  B --> C["MCPAvatar get_joints<br/>得到一帧 PN-Link joints"]
  C --> D["提取每个 joint 的原始字段<br/>name tag parent_tag children<br/>local_position local_rotation_wxyz"]
  D --> E["建立人体骨架树<br/>parent_map child_map root_joint"]
  D --> F["整理局部姿态帧<br/>local_pos[name] local_rot_wxyz[name]"]
  E --> G["Forward Kinematics<br/>按 parent tree 从 root 递推"]
  F --> G
  G --> H["PN-Link frame 全局姿态<br/>global_pos_pn[name] global_rot_wxyz_pn[name]"]
  H --> I["单位和坐标系转换<br/>unit_scale axis_map axis_sign"]
  I --> J["robot frame 全局姿态<br/>global_pos_robot[name] global_rot_wxyz_robot[name]"]
  J --> K["映射到 SONIC 24 点顺序<br/>root hip knee ankle spine neck shoulder elbow wrist hand"]
  K --> L["body_poses_np<br/>shape 24x7<br/>x y z qx qy qz qw"]
  L --> M["反算 SMPL-like 局部旋转<br/>global quat 转 local axis-angle"]
  M --> N["smpl_pose<br/>shape N x 21 x 3<br/>float32"]
  L --> O["smpl_joints<br/>shape N x 24 x 3<br/>float32"]
  L --> P["body_quat_w<br/>shape N x 4<br/>root quaternion wxyz float32"]
  M --> Q["joint_pos<br/>shape N x 29<br/>第一版全 0 后续补 wrist"]
  Q --> R["joint_vel<br/>shape N x 29<br/>第一版全 0"]
  M --> S["frame_index<br/>shape N<br/>int64 单调递增"]
  N --> T["pack_pose_message<br/>topic pose version 3"]
  O --> T
  P --> T
  Q --> T
  R --> T
  S --> T
  T --> U["SONIC ZMQ v3 pose message<br/>topic bytes + 1280-byte header + payload"]
  U --> V["gear_sonic_deploy --input-type zmq<br/>字段校验后作为 streamed motion"]
```

### 每一层数据对象

#### 1. PN-Link SDK 原始 joint 帧

PN-Link SDK 给 bridge 的不是 SONIC 姿态，而是一组人体关节对象。每个关节至少要读出这些字段：

```text
joint_frame_raw = {
  name: str,                         # 例如 Hips, Spine, LeftArm, RightFoot
  tag: int,                          # PN-Link SDK joint tag
  parent_tag: int,                   # 父关节 tag，用来建树
  children: list,                    # 子关节，用来核对 parent tree
  local_position: [x, y, z],          # 局部位置，初始按厘米理解
  local_rotation_wxyz: [w, x, y, z],  # 局部旋转，PN-Link 返回 wxyz
  default_local_position: [x, y, z],  # 可用于缺失末端点或调试骨架长度
}
```

这一层只能说明“某个关节相对父关节怎么动”，不能直接发给 SONIC。原因是 SONIC v3 需要全局 SMPL-like 人体姿态，而不是 PN-Link 的局部骨架姿态。

#### 2. 骨架树和局部姿态帧

bridge 先把一帧 joints 拆成两类数据：

```text
parent_map[name] = parent_name 或 None
child_map[name] = [child_name_0, child_name_1, ...]

local_pos[name] = [x, y, z]
local_rot_wxyz[name] = [w, x, y, z]
```

这一步的核心是把 PN-Link SDK 返回的“扁平 joint 列表”整理成“可递推的人体骨架”。SDK 一帧里会给很多 joint，但这些 joint 本身只是对象列表；要知道 `LeftHand` 的全局位置，必须先知道它挂在哪条父子链上。

骨架树描述的是人体结构，通常在运行开始后基本不变：

```text
Hips
  Spine
    Spine1
      Spine2
        Neck
          Head
        LeftShoulder
          LeftArm
            LeftForeArm
              LeftHand
        RightShoulder
          RightArm
            RightForeArm
              RightHand
  LeftUpLeg
    LeftLeg
      LeftFoot
  RightUpLeg
    RightLeg
      RightFoot
```

`parent_map` 用来回答“这个关节的父关节是谁”：

```text
parent_map["Hips"] = None
parent_map["Spine"] = "Hips"
parent_map["LeftArm"] = "LeftShoulder"
parent_map["LeftForeArm"] = "LeftArm"
parent_map["LeftHand"] = "LeftForeArm"
```

`child_map` 是反过来的索引，用来从 root 向下遍历：

```text
child_map["Hips"] = ["Spine", "LeftUpLeg", "RightUpLeg"]
child_map["LeftArm"] = ["LeftForeArm"]
child_map["LeftForeArm"] = ["LeftHand"]
```

`local_pos/local_rot_wxyz` 描述的是当前这一帧的动作，帧与帧之间会不断变化：

```text
local_pos["LeftForeArm"] = LeftForeArm 相对 LeftArm 的位置
local_rot_wxyz["LeftForeArm"] = LeftForeArm 相对 LeftArm 的旋转

local_pos["LeftHand"] = LeftHand 相对 LeftForeArm 的位置
local_rot_wxyz["LeftHand"] = LeftHand 相对 LeftForeArm 的旋转
```

所以这里有一个重要区别：

| 数据 | 是否每帧变化 | 表示什么 | 后续用途 |
|---|---|---|---|
| `parent_map` | 通常不变 | 人体骨架连接关系 | 决定 FK 递推顺序 |
| `child_map` | 通常不变 | 每个关节有哪些子关节 | 从 `Hips` 向下遍历 |
| `local_pos` | 每帧变化 | 当前帧子关节相对父关节的位置 | FK 计算全局位置 |
| `local_rot_wxyz` | 每帧变化 | 当前帧子关节相对父关节的旋转 | FK 计算全局旋转 |

举例：如果人抬左手，`parent_map["LeftHand"]` 仍然是 `"LeftForeArm"`，骨架树不变；变化的是 `LeftArm`、`LeftForeArm`、`LeftHand` 对应的 `local_rot_wxyz`，也可能包括少量 `local_pos`。

FK 使用这两类数据时，逻辑是：

```text
先找到 root = Hips
读取 Hips 的 local_pos/local_rot_wxyz，作为 root 的全局姿态
沿 child_map 向下遍历 Spine、LeftUpLeg、RightUpLeg
每个 child 使用 parent_map 找到父关节
用父关节全局姿态 + child 局部姿态，算出 child 全局姿态
```

第一轮必须打印 joint tree，确认 `Hips -> Spine -> Neck -> Head`、左右腿、左右臂链条没有断，也没有左右互换。否则 FK 递推会沿错误的父子关系计算，后面的 `smpl_joints` 和 `smpl_pose` 即使 shape 正确，也会在空间上错位。

#### 3. FK：局部姿态变全局姿态

PN-Link 的 `local_position/local_rotation` 是相对父关节的局部量。FK 把它递推成全局量：

```text
root:
  global_rot[root] = local_rot[root]
  global_pos[root] = local_pos[root] * unit_scale

child:
  global_rot[child] = global_rot[parent] * local_rot[child]
  global_pos[child] = global_pos[parent]
                    + global_rot[parent] apply (local_pos[child] * unit_scale)
```

输出：

```text
global_pos_pn[name] = [x, y, z]          # PN-Link 坐标系，单位米
global_rot_wxyz_pn[name] = [w, x, y, z] # PN-Link 坐标系，全局旋转
```

这一层要检查：站立时 head/neck 在 Hips 上方，LeftFoot/RightFoot 在 Hips 下方，抬左手时只应主要影响左臂链。

#### 4. 单位和坐标系转换

现有 PN-Link ROS2 示例使用：

```text
ros_x = position[2] / 100
ros_y = position[0] / 100
ros_z = position[1] / 100
```

所以 bridge 第一版默认：

```text
unit_scale = 0.01
axis_map = zxy
axis_sign = 1,1,1
```

位置转换：

```text
global_pos_robot = P * global_pos_pn
```

旋转转换：

```text
R_robot = P * R_pn * P^T
global_rot_wxyz_robot = quat(R_robot)
```

输出：

```text
global_pos_robot[name] = [x, y, z]          # SONIC/robot frame
global_rot_wxyz_robot[name] = [w, x, y, z] # SONIC/robot frame
```

这一层专门解决单位、左右、前后、上下和 root yaw 方向问题。不能通过修改机器人关节限位、扭矩限制或控制器安全参数来掩盖坐标错误。

#### 5. 映射成 SONIC 24 点 `body_poses_np`

SONIC/PICO helper 期望 24 点 SMPL-like 顺序。bridge 要把 PN-Link joint name 映射到固定索引：

```text
body_poses_np.shape = [24, 7]
body_poses_np[i] = [x, y, z, qx, qy, qz, qw]
```

注意这里 quaternion 从 PN-Link 内部使用的 `wxyz` 转成 `xyzw`：

```text
[w, x, y, z] -> [qx, qy, qz, qw]
```

关键映射：

| SONIC index | SONIC 语义 | PN-Link 来源 |
|---:|---|---|
| 0 | root | `Hips` |
| 1, 4, 7, 10 | left leg | `LeftUpLeg`, `LeftLeg`, `LeftFoot`, toe estimated |
| 2, 5, 8, 11 | right leg | `RightUpLeg`, `RightLeg`, `RightFoot`, toe estimated |
| 3, 6, 9, 12, 15 | torso/head | `Spine`, `Spine1`, `Spine2`, `Neck`, `Head` |
| 13, 16, 18, 20, 22 | left arm | collar estimated, `LeftShoulder`, `LeftArm`, `LeftForeArm`, `LeftHand` |
| 14, 17, 19, 21, 23 | right arm | collar estimated, `RightShoulder`, `RightArm`, `RightForeArm`, `RightHand` |

这一层输出的 `body_poses_np` 是 SONIC v3 字段生成的唯一姿态来源。

#### 6. `body_poses_np` 变成 SONIC v3 必需字段

SONIC v3 不是直接收 `body_poses_np`，而是收以下字段：

```text
data = {
  "smpl_pose":   float32 [N, 21, 3],
  "smpl_joints": float32 [N, 24, 3],
  "body_quat_w": float32 [N, 4],
  "joint_pos":   float32 [N, 29],
  "joint_vel":   float32 [N, 29],
  "frame_index": int64   [N],
}
```

各字段来源：

| v3 字段 | 来源 | 转换逻辑 |
|---|---|---|
| `smpl_joints` | `body_poses_np[:, :3]` | 24 点全局位置，batch 后变成 `[N, 24, 3]` |
| `body_quat_w` | `body_poses_np[0, 3:7]` | root quaternion 从 `xyzw` 转回 `wxyz` |
| `smpl_pose` | 24 点全局 quaternion | 按 SONIC parent tree 反算局部 axis-angle，取 21 个 body joints |
| `joint_pos` | 第一版全 0 | 后续把 wrist roll/pitch/yaw 写入索引 23-28 |
| `joint_vel` | 第一版全 0 | 后续可按 `joint_pos` 差分估计 |
| `frame_index` | bridge 内部计数器 | 每发一组 N 帧递增，部署端用它判断时序 |

`smpl_pose` 的核心转换是：

```text
root_local_rot = global_rot[root]
child_local_rot = inverse(global_rot[parent]) * global_rot[child]
axis_angle = rotvec(child_local_rot)
```

这一步把 24 点全局朝向重新变成 SMPL-like 局部旋转，因为部署端会按自己的 parent tree 解释这些局部关节旋转。

#### 7. 打包为 SONIC ZMQ v3 消息

最后调用：

```python
packed = pack_pose_message(data, topic="pose", version=3)
```

线上的二进制消息结构：

```text
[topic bytes][1280-byte JSON header][binary payload]
```

header 中记录：

```text
v = 3
topic = pose
fields = [
  smpl_pose shape [N, 21, 3] dtype f32,
  smpl_joints shape [N, 24, 3] dtype f32,
  body_quat_w shape [N, 4] dtype f32,
  joint_pos shape [N, 29] dtype f32,
  joint_vel shape [N, 29] dtype f32,
  frame_index shape [N] dtype i64,
]
```

到这里，PN-Link 原始局部骨架数据才变成 SONIC v3 可以消费的 `pose` 数据。

### 数据形态逐步变化

| 步骤 | 输入 | 处理 | 输出 | 对应计划 |
|---:|---|---|---|---|
| 1 | PN-Link 设备网络数据 | SDK 通过 `MCPApplication` 打开 UDP 链路并监听事件 | `AvatarUpdated` 事件 | `2.1 PN-Link 网络`、`2.2 Python 环境` |
| 2 | `avatar_handle` | `MCPAvatar(avatar_handle).get_joints()` 读取每帧关节 | PN-Link joint 列表 | `4. PN-Link Joints 采集`、Milestone A |
| 3 | joint name/tag/parent tag/children | `PNLinkSkeletonBuilder` 建立 parent tree，必要时使用 fallback tree | `parent_map`、`child_map`、joint tree report | `3. 新增 Bridge 脚本`、`4. PN-Link Joints 采集` |
| 4 | `local_position`、`local_rotation_wxyz`、parent tree | `PNLinkForwardKinematics` 按父子链递推 | PN-Link 坐标系下的全局 position 和 quaternion | `5. Parent Tree 与 FK`、Milestone B |
| 5 | PN-Link frame 全局姿态 | `unit_scale` 做单位转换，`axis-map/axis-sign` 做坐标轴变换 | robot frame 下的全局人体关键点 | `6. 坐标系和单位转换`、Milestone B |
| 6 | robot frame 全局关节 | `PNLinkToSmplLikeMapper` 映射到 SONIC 24 点顺序 | `body_poses_np.shape == (24, 7)` | `7. SONIC 24 点映射`、Milestone C |
| 7 | `body_poses_np` | `SonicV3PoseBuilder` 从全局姿态反算局部 axis-angle，并补齐 v3 字段 | `smpl_pose`、`smpl_joints`、`body_quat_w`、`joint_pos`、`joint_vel`、`frame_index` | `8. 生成 ZMQ v3 字段`、Milestone C |
| 8 | v3 字段字典 | 第一版 `joint_pos` 全 0，第二版再复用 PICO wrist 近似逻辑 | 29 维 IsaacLab order joint 字段，重点是 23-28 手腕关节 | `9. 手腕 6 关节` |
| 9 | v3 字段字典 | `pack_pose_message(data, topic="pose", version=3)` 生成二进制消息 | `[topic][header][payload]` ZMQ v3 消息 | `10. ZMQ 发布`、Milestone D |
| 10 | ZMQ v3 `pose` 消息 | `ZmqPosePublisher` PUB，部署端 SUB 并校验字段 | SONIC streamed motion 输入 | `10. ZMQ 发布`、Milestone E/F |
| 11 | streamed motion 参考轨迹 | `gear_sonic_deploy --input-type zmq` 跟踪外部姿态 | MuJoCo 或 G1 低幅动作 | `11. 分阶段验证`、`12. 真机低幅验证` |

### 计划步骤功能对照

| 计划章节 | 在数据转化链路中的功能 | 通过标准 |
|---|---|---|
| `0. 安全边界` | 限定所有实现和验证不能绕过机器人关节限位、扭矩限制、碰撞检测和急停逻辑 | dry-run 和 MuJoCo 先通过，真机只做低幅动作 |
| `1. 关联文件` | 明确每个转换步骤要参考的 SDK 示例、ZMQ 打包代码、PICO v3 逻辑和协议文档 | 改动集中在 bridge，不改 C++ 部署端 |
| `2. 前置环境确认` | 保证 PN-Link SDK 能收包，Python 环境能导入 `numpy/scipy/zmq/pack_pose_message` | SDK 能启动，`pack ok` |
| `3. 新增 Bridge 脚本` | 承载整条转换链路，从 SDK event loop 到 ZMQ PUB socket | CLI 参数齐全，模块边界清楚 |
| `4. PN-Link Joints 采集` | 把设备数据落成可检查的 joint list，确认每个关节的局部位置和局部旋转可用 | 关键 body joints 存在，无 NaN/Inf |
| `5. Parent Tree 与 FK` | 解决“PN-Link 是局部姿态，SONIC 需要全局姿态”的核心转换 | root/head/hand/foot 的空间关系正确 |
| `6. 坐标系和单位转换` | 把 PN-Link 坐标和单位校准到 SONIC/PICO helper 期望的 robot frame | 身高合理，左右和上下不反 |
| `7. SONIC 24 点映射` | 把 PN-Link 骨架重排成 SONIC 的 SMPL-like 24 点顺序 | `body_poses_np == (24, 7)`，缺失点有 estimated 标记 |
| `8. 生成 ZMQ v3 字段` | 从 24 点全局姿态生成部署端必需的 v3 字段 | v3 所有必需字段 shape 和 dtype 正确 |
| `9. 手腕 6 关节` | 逐步补齐 `joint_pos[23:29]`，避免第一版 wrist 逻辑影响全身链路调试 | 第一版全 0 可跑，第二版腕部无超限和跳变 |
| `10. ZMQ 发布` | 把 v3 字段序列化并通过 `pose` topic 发给 SONIC | header version 为 3，topic 为 `pose`，frame_index 单调 |
| `11. 分阶段验证` | 用 A 到 F 的 Milestone 把转换链路分段验收，定位问题时不跨层混查 | 每阶段通过后再进入下一阶段 |
| `12. 真机低幅验证` | 只在 sim 全部通过后，把同一条 `pose` 链路接入 G1 真机 | 安全员在场，`O` 急停已验证 |
| `13. 常见问题定位` | 将左右反、前后反、跳变、shape mismatch、延迟积压映射回具体转换层 | 问题能回退到 mapping、axis、FK、ZMQ 或部署层定位 |
| `14. 校验指令` | 给出文档、导入、编译、CLI、ZMQ 自测和 live dry-run 的执行入口 | 每次修改后能复跑对应命令 |

## 0. 安全边界

1. 不修改 SONIC C++ 部署端。
2. 不删除或绕过关节限位、扭矩限制、碰撞检测和急停逻辑。
3. 不直接把 PN-Link joints 发给机器人，必须经过 FK、坐标系转换、24 点映射、ZMQ v3 shape 校验。
4. 第一阶段只跑 dry-run 和 MuJoCo；确认无左右反转、无姿态跳变、`O` 急停有效后，再进入真机。
5. 真机第一轮只做站立、小幅抬手、小幅重心移动，不做大幅走动。

## 1. 关联文件

| 文件 | 作用 | 使用方式 |
|---|---|---|
| `/media/wp/新加卷/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/mocap_main.py` | PN-Link 最小 joints 示例 | 参考 `handleAvatar()` 里 `MCPAvatar.get_joints()` 的读取方式 |
| `/media/wp/新加卷/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/mocap_main_base.py` | PN-Link 网络和事件循环 | 复用或继承 `MCPBase`，保留 SDK open/close、UDP 设置和命令处理 |
| `/media/wp/新加卷/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/mocap_api.py` | PN-Link SDK wrapper | 使用 `get_root_joint()`、`get_joints()`、`get_children()`、`get_tag()`、`get_parent_joint_tag()` 建树 |
| `/media/wp/新加卷/yuelk_project/ATEC/PNlink_mocap/mocapapi_python/mocap_main_stickman_ros2.py` | 坐标/单位参考 | 现有示例用 `position[2]/100, position[0]/100, position[1]/100`，说明原始单位和轴序要校准 |
| `gear_sonic/utils/teleop/zmq/zmq_planner_sender.py` | ZMQ 打包 | 使用 `pack_pose_message(data, topic="pose", version=3)` |
| `gear_sonic/scripts/pico_manager_thread_server.py` | PICO v3 参考 | 参考 `compute_from_body_poses()`、`parent_indices`、手腕 6 关节计算和发布流程 |
| `docs/source/tutorials/zmq.md` | ZMQ v3 协议 | 核对 v3 必需字段和 shape |

## 2. 前置环境确认

### 2.1 PN-Link 网络

PN-Link SDK 示例默认从环境变量读取网络配置：

```text
PNLINK_LOCAL_IP   默认 10.42.0.101
PNLINK_LOCAL_PORT 默认 8002
PNLINK_SERVER_IP  默认 10.42.0.202
PNLINK_SERVER_PORT 默认 8080
```

实施前先确认：

```bash
ip addr
ping <pnlink-server-ip>
```

通过标准：

```text
Linux 主机存在 PNLINK_LOCAL_IP 对应网卡地址
PN-Link server IP 可达
UDP local port 未被其他 PN-Link 程序占用
```

如果 IP 不一致，启动 bridge 前显式设置：

```bash
export PNLINK_LOCAL_IP=<linux-host-ip>
export PNLINK_LOCAL_PORT=8002
export PNLINK_SERVER_IP=<pnlink-server-ip>
export PNLINK_SERVER_PORT=8080
```

### 2.2 Python 环境

在 SONIC 仓库根目录检查 ZMQ 打包依赖：

```bash
source .venv_teleop/bin/activate
python -c "import numpy, scipy, zmq; from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message; print('pack ok')"
```

在 PN-Link SDK 目录检查 SDK 示例能启动：

```bash
cd /media/wp/新加卷/yuelk_project/ATEC/PNlink_mocap/mocapapi_python
python mocap_main.py
```

通过标准：

```text
SDK app open 成功
按 N 后能 start capture
handleAvatar() 持续收到 AvatarUpdated
能打印 joints name、local position、local rotation
```

## 3. 新增 Bridge 脚本

新增脚本：

```text
gear_sonic/scripts/pnlink_zmq_bridge.py
```

不要改 PICO 代码，不要改 C++ 部署端。bridge 的内部模块按以下职责组织：

```text
PNLinkMCPBridge(MCPBase)
  继承或复用 PN-Link 的 MCPBase
  在 handleAvatar() 中读取 MCPAvatar.get_joints()
  维护 frame_index、timestamp、latest frame

PNLinkSkeletonBuilder
  读取 joint name、tag、children、parent tag
  建立 PN-Link parent tree
  打印和保存 joint tree / mapping report

PNLinkForwardKinematics
  输入 local position + local quaternion
  按 parent tree 递推 global position + global quaternion

PNLinkToSmplLikeMapper
  将 PN-Link 全局骨架映射为 SONIC 24 点顺序
  输出 body_poses_np [24, 7]

SonicV3PoseBuilder
  调用 compute_from_body_poses() 或拆出的通用 helper
  生成 smpl_pose、smpl_joints、body_quat_w、joint_pos、joint_vel、frame_index

ZmqPosePublisher
  调用 pack_pose_message(data, topic="pose", version=3)
  PUB 到 tcp://*:5556
```

建议 CLI：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py \
  --zmq-bind tcp://*:5556 \
  --topic pose \
  --target-fps 50 \
  --num-frames-to-send 5 \
  --unit-scale 0.01 \
  --print-rate \
  --record-dir outputs/pnlink_debug
```

调试参数：

| 参数 | 作用 |
|---|---|
| `--dry-run` | 只读取 PN-Link，不发布 ZMQ |
| `--print-joints` | 打印 joint name、tag、parent tag、SONIC 24 点映射 |
| `--debug-pose` | 打印 FK 后 root/neck/左右手/左右脚位置和朝向 |
| `--validate-smpl` | 检查 24 点、SMPL 字段 shape 和数值 |
| `--validate-wrist` | 检查 `joint_pos/joint_vel` 和手腕 6 关节 |
| `--self-test-zmq` | 用 mock 数据打包并解析 ZMQ v3 header |
| `--publish-mock` | 不接 PN-Link，发布静止 mock pose 给 SONIC |
| `--record-dir` | 保存原始 joints、FK 结果和 ZMQ npz |

## 4. PN-Link Joints 采集

在 `handleAvatar()` 中读取：

```python
avatar = MCPAvatar(avatar_handle)
joints = avatar.get_joints()
root_joint = avatar.get_root_joint()
```

每个 joint 至少采集：

```text
name = joint.get_name()
tag = joint.get_tag()
parent_tag = joint.get_parent_joint_tag(tag)
children = joint.get_children()
local_position = joint.get_local_position()
local_rotation_wxyz = joint.get_local_rotation()
default_local_position = joint.get_default_local_position()
```

第一轮 dry-run 只做采集和打印：

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pnlink_zmq_bridge.py --print-joints --dry-run
```

通过标准：

```text
能看到 Hips、Spine、Spine1/Spine2、Neck、Head
能看到 LeftUpLeg/LeftLeg/LeftFoot 和 RightUpLeg/RightLeg/RightFoot
能看到 LeftShoulder/LeftArm/LeftForeArm/LeftHand
能看到 RightShoulder/RightArm/RightForeArm/RightHand
joint tag 和 parent tag 稳定
每帧 local position / local rotation 无 None、NaN、Inf
```

如果 SDK parent tag 不可靠，使用 `mocap_main_stickman_ros2.py` 中的 `links_parent` 作为 fallback parent tree。

## 5. Parent Tree 与 FK

PN-Link 的 `get_local_position()` 和 `get_local_rotation()` 是局部姿态，不能直接发给 SONIC。必须按 parent tree 递推得到全局姿态。

FK 输入：

```text
local_position[joint] = (x, y, z)
local_quat_wxyz[joint] = (w, x, y, z)
parent[joint] = parent joint name 或 None
```

FK 输出：

```text
global_position[joint] = (x, y, z)
global_quat_wxyz[joint] = (w, x, y, z)
```

递推逻辑：

```text
root:
  global_rot[root] = local_rot[root]
  global_pos[root] = local_pos[root] * unit_scale

child:
  global_rot[child] = global_rot[parent] * local_rot[child]
  global_pos[child] = global_pos[parent] + global_rot[parent] * (local_pos[child] * unit_scale)
```

注意事项：

1. `unit_scale` 默认先用 `0.01`，因为现有 ROS2 示例中位置做了 `/100`。
2. PN-Link rotation API 返回 `(w, x, y, z)`；内部可以保留 wxyz，但写入 `body_poses_np` 时必须转成 `qx, qy, qz, qw`。
3. FK 后先只看 root、neck、left hand、right hand、left foot、right foot，不急着发布 ZMQ。

验证命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --debug-pose --dry-run
```

验证动作：

| 动作 | 通过标准 |
|---|---|
| 标准站立 | neck/head 在 root 上方，双脚在 root 下方 |
| 抬左手 | left hand 变化明显，right hand 基本稳定 |
| 抬右手 | right hand 变化明显，left hand 基本稳定 |
| 抬左脚 | left foot 高度增大，right foot 稳定 |
| 抬右脚 | right foot 高度增大，left foot 稳定 |
| 原地转身 | root yaw 连续变化，无 180 度跳变 |

## 6. 坐标系和单位转换

目标是把 PN-Link FK 后的全局姿态统一到 SONIC/PICO helper 期望的坐标约定，再生成 SONIC ZMQ v3 字段。

现有 ROS2 示例使用：

```text
ros_x = position[2] / 100
ros_y = position[0] / 100
ros_z = position[1] / 100
```

这说明至少要验证两件事：

1. PN-Link 原始位置单位大概率不是米，初始按厘米到米处理。
2. PN-Link 原始坐标轴和 SONIC robot frame 不一定一致，需要显式轴变换。

建议 bridge 暴露坐标变换配置：

```text
--unit-scale 0.01
--axis-map zxy
--axis-sign 1,1,1
--yaw-offset 0.0
```

落地时先用硬编码默认值，调通后再做成参数。不要通过修改机器人关节限位或控制器安全参数来掩盖坐标错误。

通过标准：

```text
成人站立高度大约 1.4 m 到 2.1 m
左手在人体左侧，右手在人体右侧
抬脚时对应 foot 的 z 增大
原地转身时 root yaw 连续
所有输出无 NaN/Inf
```

## 7. SONIC 24 点映射

bridge 要输出：

```text
body_poses_np.shape = [24, 7]
body_poses_np[i] = [x, y, z, qx, qy, qz, qw]
```

这 24 点必须是全局姿态。`compute_from_body_poses()` 会按 PICO 的 parent tree 从全局姿态反算局部 axis-angle，所以顺序和 parent tree 必须一致。

PICO 参考 parent tree：

```python
parent_indices = [
    -1,
    0, 0, 0,
    1, 2, 3,
    4, 5, 6,
    7, 8, 9,
    9, 9,
    12, 13, 14,
    16, 17, 18, 19, 20, 22,
]
```

初始映射建议以实际 PN-Link joint name 为准，优先覆盖这些关键点：

| SONIC 语义 | PN-Link 候选 |
|---|---|
| pelvis/root | `Hips` |
| spine | `Spine`, `Spine1`, `Spine2` |
| neck/head | `Neck`, `Neck1`, `Head` |
| left leg | `LeftUpLeg`, `LeftLeg`, `LeftFoot`, `LeftTiptoe` |
| right leg | `RightUpLeg`, `RightLeg`, `RightFoot`, `RightTiptoe` |
| left arm | `LeftShoulder`, `LeftArm`, `LeftForeArm`, `LeftHand` |
| right arm | `RightShoulder`, `RightArm`, `RightForeArm`, `RightHand` |

如果 SONIC 24 点中某些 toe/hand end 点 PN-Link 没有直接输出，可临时使用 default offset 或相邻末端点推导，但必须在 mapping report 中标记为 estimated。

验证命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --validate-smpl --dry-run
```

通过标准：

```text
body_poses_np.shape == (24, 7)
smpl_pose.shape == (21, 3) 或 batch 后 (N, 21, 3)
smpl_joints.shape == (24, 3) 或 batch 后 (N, 24, 3)
左右手、左右脚没有互换
站立、抬手、抬脚方向正确
```

## 8. 生成 ZMQ v3 字段

SONIC v3 最低字段：

| 字段 | shape | dtype | 说明 |
|---|---:|---|---|
| `smpl_pose` | `[N, 21, 3]` | `float32` | 21 个身体关节 axis-angle |
| `smpl_joints` | `[N, 24, 3]` | `float32` | 24 个 SMPL-like joint position |
| `body_quat_w` | `[N, 4]` | `float32` | root quaternion，顺序 `wxyz` |
| `joint_pos` | `[N, 29]` | `float32` | IsaacLab order；至少手腕 6 关节 |
| `joint_vel` | `[N, 29]` | `float32` | 第一版全 0 |
| `frame_index` | `[N]` | `int64` | 单调递增 |

建议每条 ZMQ message 包含 `N=5` 帧：

```text
target_fps = 50
num_frames_to_send = 5
```

第一版 v3 数据构造：

```python
data = {
    "smpl_pose": smpl_pose.astype(np.float32),
    "smpl_joints": smpl_joints.astype(np.float32),
    "body_quat_w": body_quat_w.astype(np.float32),
    "joint_pos": joint_pos.astype(np.float32),
    "joint_vel": np.zeros((N, 29), dtype=np.float32),
    "frame_index": frame_index.astype(np.int64),
}
msg = pack_pose_message(data, topic="pose", version=3)
```

可选字段先不做强依赖：

```text
vr_position
vr_orientation
left_hand_joints
right_hand_joints
heading_increment
```

### 8.1 腿部高度偏低的修复路线

现象：

```text
操作者站立，PN-Link debug 中 Hips/Neck/Head/Foot 高度看起来像正常人体站姿
MuJoCo 中机器人却跪下或接近跪倒
部署端仍能收到 protocol_version=3、encode_mode=2 的 pose 数据
手臂姿态大致跟随，主要错误集中在腿部高度和支撑姿态
```

判断：

```text
通信链路不是主因
上肢 joint name、左右映射和基础轴变换不是主因
不要通过修改机器人关节限位、扭矩限制、PD 增益、默认站姿来掩盖问题
应优先修正 PN-Link -> SONIC v3 中 lower-body/root-height 的姿态语义
```

根因方向：

1. 当前 bridge 的 `smpl_joints` 容易被实现成 PN-Link FK 后的 24 点全局位置。
2. PICO 原生流程不是直接把外部人体全局关节点塞给部署端，而是先从 `body_poses_np` 反算 SMPL-like local pose，再用 SMPL helper 生成 root-local 的 `smpl_joints_local`。
3. SONIC v3 的腿部和躯干高度对 `smpl_joints` 的 root-local 几何非常敏感；手臂看起来正确不代表腿部高度语义正确。

因此修复优先级应是：先让 PN-Link bridge 生成与 PICO 同源的 `smpl_pose/smpl_joints/body_quat_w`，再考虑额外的站立高度标定。

#### 第一步：增加腿部高度诊断

在 `pnlink_zmq_bridge.py` 的 `--debug-pose` 或 `--validate-smpl` 输出中增加以下诊断值：

```text
floor_z = min(LeftFoot.z, RightFoot.z)
hip_height = Hips.z - floor_z
head_height = Head.z - floor_z
left_knee_height = LeftLeg.z - floor_z
right_knee_height = RightLeg.z - floor_z
left_ankle_height = LeftFoot.z - floor_z
right_ankle_height = RightFoot.z - floor_z
```

站立时的通过标准：

```text
head_height 大约 1.4 m 到 2.1 m
hip_height 大约 0.7 m 到 1.2 m
左右脚高度接近，差值小于 0.08 m
左右膝高度接近，且在 foot 和 hip 之间
抬左脚时 LeftFoot.z 明显增加，RightFoot.z 基本稳定
抬右脚时 RightFoot.z 明显增加，LeftFoot.z 基本稳定
```

如果这些值正常，但机器人仍跪倒，说明 PN-Link FK/坐标高度本身不是主因，问题在 `smpl_joints/smpl_pose` 的 SONIC 语义。

#### 第二步：复用 PICO 的 SMPL 生成路径

目标是让 PN-Link bridge 生成的 v3 字段尽量接近 PICO streamer 的输出，而不是发送自定义全局骨架点。

参考文件：

```text
gear_sonic/scripts/pico_manager_thread_server.py
  compute_from_body_poses()
  process_smpl_joints()

gear_sonic/scripts/pnlink_zmq_bridge.py
  SonicV3PoseBuilder.compute()
```

实现方向：

```python
# 1. PN-Link FK + axis transform 后仍得到 body_poses_np: [24, 7]
#    每行 [x, y, z, qx, qy, qz, qw]

# 2. 用与 PICO 相同的 parent_indices 从 global quat 反算 local axis-angle
positions = body_poses_np[:, :3]
global_quats_wxyz = body_poses_np[:, [6, 3, 4, 5]]
global_rots = sRot.from_quat(global_quats_wxyz, scalar_first=True)

# 注意：PICO 路径中有 global_rots * R_y(180deg) 的坐标修正。
# PN-Link 路径应通过 dry-run 比较决定是否保留同样修正，而不是凭感觉改轴。
```

然后按 PICO 路径生成：

```text
body_pose_69 = local_axis_angle[1:].flatten()      # 23 * 3
global_orient = local_axis_angle[0]                # root axis-angle
transl = positions[0]                              # root position，仅用于保持接口兼容
latest_data = process_smpl_joints(body_pose_69, global_orient, transl)

smpl_pose = latest_data["smpl_pose"][:, :63].reshape(21, 3)
smpl_joints = latest_data["smpl_joints_local"][0]  # 关键：root-local SMPL joints
body_quat_w = latest_data["global_orient_quat"][0]
```

也可以先把 `compute_from_body_poses()` 和 `process_smpl_joints()` 抽成共享 helper，避免在 PN-Link bridge 中复制一份容易漂移的逻辑。

验收标准：

```text
PN-Link bridge 输出的 smpl_joints 不再是全局 Hips.z≈1.0 的坐标
smpl_joints 应围绕 root-local 人体骨架，pelvis/root 附近接近原点
站立时左右 hip/knee/ankle/toe 的相对高度合理
MuJoCo 中站立 10 秒不再直接跪倒或 fallen height < 0.3 m
```

#### 第三步：站立标定只补 root/leg 高度，不动上肢

因为目前手臂姿态已经大致正确，后续标定应尽量局部作用在 lower-body/root-height，不要重新大幅改全身坐标系。

建议新增显式标定命令或参数：

```text
--calibrate-stand
--stand-height-normalize
--target-hip-height 0.95
--min-robot-base-height 0.55
```

标定时操作者保持 PN-Link 标准站姿，bridge 捕获一帧：

```text
stand_floor_z = min(LeftFoot.z, RightFoot.z)
stand_hip_height = Hips.z - stand_floor_z
stand_head_height = Head.z - stand_floor_z
stand_root_yaw = yaw(Hips rotation)
```

运行时只做温和归一化：

```text
1. 以双脚较低点作为人体地面，去掉整体 z 漂移
2. root yaw 以站立标定帧为零点，避免朝向慢漂
3. 如果 hip_height 明显偏离正常范围，只缩放 lower-body 高度，不改变手臂相对肩部姿态
4. 对高度缩放加限幅，例如 0.85 到 1.15，避免突然把腿拉长或压短
```

禁止项：

```text
不要删除或放宽机器人关节限位
不要提高扭矩限制来硬追踪错误参考姿态
不要关闭碰撞检测或摔倒保护
不要为了让腿伸直而直接改 deployment default_angles
```

#### 第四步：用 lower-body freeze 做定位

如果 PICO 同源 SMPL 路径仍然有腿部问题，可以增加一个仅用于仿真的诊断参数：

```text
--freeze-lower-body
```

含义：

```text
保留 PN-Link 的上肢、头部、躯干输入
将 hip/knee/ankle/toe 的 smpl_pose 暂时置为 neutral standing
smpl_joints lower-body 使用同一 neutral standing 模板
```

判断：

```text
如果 freeze lower-body 后机器人能站住，同时手臂仍能跟随：
  lower-body pose/joints 生成有问题

如果 freeze lower-body 后仍然跪倒：
  root/body_quat_w、部署端模式或 streamed motion 合并逻辑仍有问题
```

该参数只用于 MuJoCo 定位，不进入真机常规流程。

## 9. 手腕 6 关节

v3 中 `joint_pos` 的 29 维只要求 6 个手腕关节有意义，其余可以先填 0。

索引：

```text
23: left wrist roll
24: right wrist roll
25: left wrist pitch
26: right wrist pitch
27: left wrist yaw
28: right wrist yaw
```

实施顺序：

1. 第一版先让 29 维 `joint_pos` 全 0，确认全身 SMPL-like 姿态链路稳定。
2. 第二版复用 PICO 近似逻辑，从 SMPL elbow/wrist axis-angle 分解 wrist roll/pitch/yaw。
3. 每次启用 wrist 后都先跑 `--validate-wrist --dry-run` 和 MuJoCo，不直接上真机。

验证命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --validate-wrist --dry-run
```

通过标准：

```text
joint_pos.shape == (N, 29)
joint_vel.shape == (N, 29)
joint_pos[:, [23, 24, 25, 26, 27, 28]] 无 NaN/Inf
腕部角度没有明显超过机器人安全范围
```

## 10. ZMQ 发布

bridge 用 PUB socket 绑定：

```text
tcp://*:5556
```

发送：

```python
packed = pack_pose_message(data, topic="pose", version=3)
socket.send(packed)
```

建议：

1. `frame_index` 单调递增。
2. 只发布最新重采样窗口，旧帧延迟过大时丢弃。
3. SONIC 侧使用 `--zmq-conflate`，避免外部动作积压。
4. 打印 `recv_fps`、`publish_fps`、`mean_latency_ms`、`max_latency_ms`、`dropped_frames`。

ZMQ 自检：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --self-test-zmq
```

通过标准：

```text
header v == 3
topic == pose
字段齐全
shape 与 dtype 正确
```

## 11. 分阶段验证

### Milestone A: SDK joints dry-run

目标：

```text
PN-Link SDK -> MCPAvatar.get_joints() -> print joints
```

命令：

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pnlink_zmq_bridge.py --print-joints --dry-run
```

验收：

```text
关键 body joints 都能看到
parent tree 能建立
frame 持续更新
无 None/NaN/Inf
```

### Milestone B: FK 和坐标验证

目标：

```text
local joints -> global joints -> robot-frame keypoints
```

命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --debug-pose --dry-run
```

验收：

```text
root/neck/left hand/right hand/left foot/right foot 方向正确
单位为米
抬左手、抬右手、抬左脚、抬右脚无左右反转
```

### Milestone C: 24 点 SMPL-like 数据

目标：

```text
global joints -> body_poses_np [24, 7] -> smpl_pose/smpl_joints
```

命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --validate-smpl --dry-run
```

验收：

```text
body_poses_np=(24,7)
smpl_pose=(21,3)
smpl_joints=(24,3)
body_quat_w=(4,)
所有字段无 NaN/Inf
```

### Milestone D: ZMQ v3 自测

目标：

```text
mock data -> pack_pose_message(version=3) -> header parse
```

命令：

```bash
python gear_sonic/scripts/pnlink_zmq_bridge.py --self-test-zmq
```

验收：

```text
ZMQ v3 pack self-test ok
```

### Milestone E: 发布 mock 给 SONIC

目标：

```text
pnlink_zmq_bridge.py --publish-mock -> SONIC deploy sim
```

Terminal 1:

```bash
source .venv_sim/bin/activate
python gear_sonic/scripts/run_sim_loop.py
```

Terminal 2:

```bash
cd gear_sonic_deploy
source scripts/setup_env.sh
./deploy.sh \
  --input-type manager \
  --output-type all \
  --zmq-host localhost \
  --print-leg-targets \
  --print-leg-target-interval 50 \
  --loop-timing-interval 0 \
  sim
```

Terminal 3:

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pnlink_zmq_bridge.py \
  --publish-mock \
  --zmq-bind tcp://*:5556 \
  --topic pose \
  --target-fps 50 \
  --num-frames-to-send 5
```

验收：

```text
部署端不报 missing field
部署端不报 shape mismatch
MuJoCo 中机器人不突然大幅动作
O 急停有效
```

### Milestone F: PN-Link live + MuJoCo

目标：

```text
PN-Link live joints -> bridge -> ZMQ v3 -> SONIC sim
```

Terminal 3 改为：

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pnlink_zmq_bridge.py \
  --zmq-bind tcp://*:5556 \
  --topic pose \
  --target-fps 50 \
  --num-frames-to-send 5 \
  --unit-scale 0.01 \
  --print-rate \
  --record-dir outputs/pnlink_debug
```

仿真动作验收：

| 动作 | 通过标准 |
|---|---|
| 站立 10 秒 | 机器人无大幅抖动或突然下蹲 |
| 左手小幅抬起 | MuJoCo 中左侧响应 |
| 右手小幅抬起 | MuJoCo 中右侧响应 |
| 小幅下蹲 | 躯干高度连续下降 |
| 左右踏步 | 对应脚动作正确 |
| `ENTER` 暂停 | 机器人不继续跟随外部人体 |
| 恢复前对齐姿态再 `ENTER` | 恢复无突然冲击 |
| `O` 急停 | 控制立即退出 |

## 12. 真机低幅验证

真机前置条件：

```text
SDK joints dry-run 通过
FK/坐标验证通过
24 点 SMPL-like 验证通过
ZMQ v3 mock + sim 通过
PN-Link live + sim 通过
O 急停在仿真中多次验证
```

真机部署端：

```bash
cd gear_sonic_deploy
source scripts/setup_env.sh
bash deploy.sh --input-type zmq \
  --zmq-host <bridge-ip> \
  --zmq-port 5556 \
  --zmq-topic pose \
  --zmq-conflate \
  real
```

PN-Link bridge：

```bash
source .venv_teleop/bin/activate
python gear_sonic/scripts/pnlink_zmq_bridge.py \
  --zmq-bind tcp://*:5556 \
  --topic pose \
  --target-fps 50 \
  --num-frames-to-send 5 \
  --unit-scale 0.01 \
  --print-rate \
  --record-dir outputs/pnlink_real_debug
```

真机动作顺序：

1. 安全员准备按 `O`。
2. 操作者站到初始姿态。
3. bridge 确认 `publish_fps` 稳定、无 NaN/Inf。
4. 部署端按 `]` 启动控制系统。
5. 部署端按 `ENTER` 进入 ZMQ streaming。
6. 先站立 10 秒。
7. 左右手分别小幅抬起。
8. 小幅重心左右移动。
9. 小幅屈膝。
10. 所有动作稳定后，才考虑脚步动作。

任意一次出现方向错误、跳变、持续延迟、异常关节姿态，立即按 `O`，停止真机测试，回到仿真和日志回放。

## 13. 常见问题定位

### 左右反了

先检查 PN-Link joint mapping 和坐标轴变换。不要修改机器人关节限位或控制器安全参数来补偿。

### 前后反了

检查 PN-Link 全局坐标到 robot frame 的旋转矩阵，以及 root yaw 的符号。

### 抬脚时机器人抽动

优先检查 foot/toe 映射、FK parent tree、单位尺度和局部/全局旋转转换。

### 姿态突然跳变

检查 quaternion 顺序、符号连续性、frame_index 是否单调、旧帧是否积压。

### v3 报缺字段

确认 bridge 至少发布：

```text
smpl_pose
smpl_joints
body_quat_w
joint_pos
joint_vel
frame_index
```

并且所有字段第一维 `N` 一致。

### 延迟越来越大

部署端启用 `--zmq-conflate`，bridge 端只保留最新重采样窗口，丢弃旧帧。

## 14. 校验指令

文档检查：

```bash
sed -n '1,260p' docs_ai/pn_link.md
sed -n '260,620p' docs_ai/pn_link.md
rg -n "PN-Link|MCPAvatar|pnlink_zmq_bridge|body_poses_np|ZMQ v3" docs_ai/pn_link.md
```

ZMQ 打包检查：

```bash
source .venv_teleop/bin/activate
python -c "from gear_sonic.utils.teleop.zmq.zmq_planner_sender import pack_pose_message; print('pack ok')"
```

后续新增 bridge 后增加：

```bash
source .venv_teleop/bin/activate
python -m py_compile gear_sonic/scripts/pnlink_zmq_bridge.py
python gear_sonic/scripts/pnlink_zmq_bridge.py --help
python gear_sonic/scripts/pnlink_zmq_bridge.py --self-test-zmq
python gear_sonic/scripts/pnlink_zmq_bridge.py --print-joints --dry-run
python gear_sonic/scripts/pnlink_zmq_bridge.py --debug-pose --dry-run
python gear_sonic/scripts/pnlink_zmq_bridge.py --validate-smpl --dry-run
```
