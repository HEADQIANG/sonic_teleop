# Dex1 XML 修复记录

本文记录本次对 G1 + Dex1 MuJoCo XML 的修复思路、参考来源、具体改动和验证方式。目标是解决运行：

```bash
python gear_sonic/scripts/run_sim_loop.py --hand-type dex1
```

时出现的机器人悬空后拦腰下掉、Dex1 安装方向异常、夹爪位置不对、以及手部出现多余部件的问题。

## 1. 问题现象

本次排查过程中主要观察到以下现象：

- 机器人初始化后会从悬空状态向下掉，甚至出现 MuJoCo 发散：

```text
Warning: Robot has fallen, height: 0.198 m
WARNING: Nan, Inf or huge value in QACC at DOF 0. The simulation is unstable.
```

- Dex1 看起来安装方向不对，夹爪没有出现在预期位置。
- 修正安装位置后，夹爪附近仍然出现红框标注的额外结构。
- 这些额外结构位于 Dex1 指爪附近，看起来像是重复装配或多余的机械件。

最终判断：红框里的额外结构不是新的关节或多装了一套夹爪，而是 `dex1_col_1` / `dex1_col_2` 这两个碰撞 mesh 被 MuJoCo 当作可见 geom 渲染出来了。

## 2. 修复原则

这次没有从零重写 G1 机器人模型，而是采用以下策略：

- G1 主体、关节层级、惯量和基础属性尽量沿用 dex3 版本中已经稳定的结构。
- 只替换末端执行器相关内容，即左右手 wrist 末端之后挂载 Dex1。
- Dex1 的安装方式参考 Unitree 官方/已有工程中的 G1 + Dex1 XML。
- 缺失 mesh 从参考工程的 `meshes` 目录补齐。
- 对视觉 mesh 和碰撞 mesh 做区分，避免碰撞 mesh 被当成外观件显示。

## 3. 参考文件

参考 XML：

```text
/media/wp/新加卷1/yuelk_project/unitree_rl/unitree_ros/robots/g1_description/g1_29dof_mode_15_with_dex1_1.xml
```

参考 mesh 目录：

```text
/media/wp/新加卷1/yuelk_project/unitree_rl/unitree_ros/robots/g1_description/meshes
```

当前修复目标 XML：

```text
gear_sonic/data/robot_model/model_data/g1/g1_31dof_with_dex1.xml
```

当前运行使用的 scene：

```text
gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml
```

## 4. Mesh 资源补齐

从参考 mesh 目录复制了 Dex1 和 5010 wrist 相关 mesh 到当前工程：

```text
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_base_link.STL
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_finger_link_1.STL
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_finger_link_2.STL
gear_sonic/data/robot_model/model_data/g1/meshes/left_wrist_roll_link_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/left_wrist_pitch_link_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/left_wrist_yaw_link_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/right_wrist_roll_link_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/right_wrist_pitch_link_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/right_wrist_yaw_link_5010.STL
```

当前 XML 中对应 asset 配置为：

```xml
<mesh name="left_wrist_roll_link" file="left_wrist_roll_link_5010.STL" />
<mesh name="left_wrist_pitch_link" file="left_wrist_pitch_link_5010.STL" />
<mesh name="left_wrist_yaw_link" file="left_wrist_yaw_link_5010.STL" />

<mesh name="right_wrist_roll_link" file="right_wrist_roll_link_5010.STL" />
<mesh name="right_wrist_pitch_link" file="right_wrist_pitch_link_5010.STL" />
<mesh name="right_wrist_yaw_link" file="right_wrist_yaw_link_5010.STL" />

<mesh name="Dex1_base_link" file="Dex1_base_link.STL" />
<mesh name="Dex1_finger_link_1" file="Dex1_finger_link_1.STL" />
<mesh name="Dex1_finger_link_2" file="Dex1_finger_link_2.STL" />
<mesh name="dex1_col_1" file="dex1_col_1.stl" />
<mesh name="dex1_col_2" file="dex1_col_2.stl" />
```

说明：

- mesh 名称保持和原 G1/dex3 结构兼容，例如仍叫 `left_wrist_yaw_link`。
- 文件路径切换到参考模型里的 `*_5010.STL`，使 wrist 外观和 Dex1 安装方式匹配。
- `dex1_col_1` / `dex1_col_2` 保留 asset 定义，但不再作为可见部件使用。

## 5. Wrist 与 Dex1 安装位置

参考 Dex1 XML 后，将左右 wrist yaw 到 Dex1 的安装链路调整为：

```xml
<body name="left_wrist_yaw_link" pos="0.051 0 0">
  ...
  <body name="left_dex1_base_link" pos="0.0415 0 0">
    ...
  </body>
</body>
```

右手同理：

```xml
<body name="right_wrist_yaw_link" pos="0.051 0 0">
  ...
  <body name="right_dex1_base_link" pos="0.0415 0 0">
    ...
  </body>
</body>
```

关键点：

- `left_wrist_yaw_link` / `right_wrist_yaw_link` 的 `pos` 使用 `0.051 0 0`。
- `left_dex1_base_link` / `right_dex1_base_link` 的 `pos` 使用 `0.0415 0 0`。
- Dex1 base 的 inertial 参数使用参考 XML 中的值：

```xml
<inertial
  pos="0.043853 -0.0001306 1.4003e-05"
  quat="0.707178 0.00288065 -0.707017 0.00419867"
  mass="0.19138"
  diaginertia="3.93639e-05 5.86084e-05 7.48436e-05" />
```

这一步解决的是 Dex1 装配位置和方向不自然的问题。

## 6. Dex1 指爪结构

左右手 Dex1 均包含：

- `*_dex1_base_link`
- `*_dex1_finger_link_1`
- `*_dex1_finger_link_2`

指爪关节仍使用 `finger_motor` class，以复用当前工程已有的 damping/friction/actuator 设置：

```xml
<joint
  name="left_dex1_finger_joint_1"
  pos="0 0 0"
  axis="0 -1 0"
  type="slide"
  range="-0.02 0.0245"
  actuatorfrcrange="-20 20"
  class="finger_motor" />
```

```xml
<joint
  name="left_dex1_finger_joint_2"
  pos="0 0 0"
  axis="0 1 0"
  type="slide"
  range="-0.02 0.0245"
  actuatorfrcrange="-20 20"
  class="finger_motor" />
```

右手对应 joint 名称为：

```text
right_dex1_finger_joint_1
right_dex1_finger_joint_2
```

## 7. 多余部件的根因与处理

红框标出的多余部件来自以下 geom：

```xml
<geom type="mesh" rgba="0.41176 0.41176 0.41176 1" mesh="dex1_col_1" />
<geom type="mesh" rgba="0.89804 0.91765 0.92941 1" mesh="dex1_col_2" />
```

这些 geom 使用的是 `dex1_col_1.stl` / `dex1_col_2.stl`。从命名和体积上判断，它们是碰撞网格，不是视觉外观网格。MuJoCo 默认会渲染 geom，所以它们被直接显示到了画面里，看起来就像手上多装了一些零件。

修复方式是把左右手四个 `dex1_col_*` geom 改为透明、无碰撞、无密度，并放入 `group="3"`：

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

```xml
<geom
  type="mesh"
  contype="0"
  conaffinity="0"
  group="3"
  density="0"
  rgba="0 0 0 0"
  mesh="dex1_col_2" />
```

当前左右手均已这样处理：

```text
left_dex1_finger_link_1  -> dex1_col_1 hidden
left_dex1_finger_link_2  -> dex1_col_2 hidden
right_dex1_finger_link_1 -> dex1_col_1 hidden
right_dex1_finger_link_2 -> dex1_col_2 hidden
```

这样处理后，画面中只保留真正的 Dex1 视觉 mesh：

```xml
<geom type="mesh" contype="0" conaffinity="0" group="1" density="0" rgba="0.41176 0.41176 0.41176 1" mesh="Dex1_finger_link_1" />
<geom type="mesh" contype="0" conaffinity="0" group="1" density="0" rgba="0.89804 0.91765 0.92941 1" mesh="Dex1_finger_link_2" />
```

注意：

- 这次为了优先解决“多余部件显示”和仿真稳定问题，`dex1_col_*` 被同时设为不可见和不参与接触。
- 如果后续需要 Dex1 真实夹取物体，不建议直接恢复这两个原始 collision mesh 的可见/碰撞属性。
- 更合适的做法是单独为指爪创建尺寸合理的 capsule/box/simple mesh collision geom，并只让这些简化碰撞体参与接触。

## 8. 当前验证结果

### 8.1 MuJoCo XML 加载

验证命令：

```bash
.venv_sim/bin/python -c "import mujoco; p='gear_sonic/data/robot_model/model_data/g1/scene_31dof_atec_task_b_dex1_small.xml'; m=mujoco.MjModel.from_xml_path(p); print('loaded', 'nq', m.nq, 'nv', m.nv, 'nu', m.nu, 'ngeom', m.ngeom)"
```

结果：

```text
loaded nq 61 nv 57 nu 33 ngeom 118
```

说明 XML、mesh 路径和模型结构可以被 MuJoCo 正常解析。

### 8.2 离屏渲染检查

使用 `MUJOCO_GL=egl` 对当前 scene 做过离屏渲染检查。修复后，红框中原本出现的 `dex1_col_*` 大块碰撞外壳已经不再显示，画面中只保留 Dex1 base 和两片指爪。

### 8.3 短时无界面仿真

验证命令：

```bash
timeout 8s .venv_sim/bin/python gear_sonic/scripts/run_sim_loop.py --hand-type dex1 --no-enable-onscreen
```

结果：

```text
1779197044.265840 [0]     python: selected interface "lo" is not multicast-capable: disabling multicast
```

该命令因为 `timeout 8s` 正常超时退出，期间没有再看到：

```text
Warning: Robot has fallen
WARNING: Nan, Inf or huge value in QACC
```

说明当前 Dex1 XML 至少在短时启动阶段不再触发之前的掉落和 QACC 发散问题。

## 9. 文件状态提醒

当前模型目录中的 XML 和 mesh 文件属于 ignored 文件：

```text
gear_sonic/data/robot_model/model_data/g1/g1_31dof_with_dex1.xml
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_base_link.STL
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_finger_link_1.STL
gear_sonic/data/robot_model/model_data/g1/meshes/Dex1_finger_link_2.STL
gear_sonic/data/robot_model/model_data/g1/meshes/dex1_col_1.stl
gear_sonic/data/robot_model/model_data/g1/meshes/dex1_col_2.stl
gear_sonic/data/robot_model/model_data/g1/meshes/left_wrist_*_5010.STL
gear_sonic/data/robot_model/model_data/g1/meshes/right_wrist_*_5010.STL
```

这意味着：

- 本机运行会使用这些修复后的文件。
- 如果要让其他机器或仓库环境复现，需要额外同步这些 ignored 文件，或调整 `.gitignore` / 资源管理方式。

## 10. 后续建议

后续如果要继续提升 Dex1 仿真的真实性，建议按以下顺序处理：

1. 保持当前视觉 mesh 不变，先不要恢复 `dex1_col_*` 的碰撞。
2. 为 Dex1 指爪单独添加简化 collision geom，例如 capsule 或 box。
3. 给简化 collision geom 设置合理的 `contype` / `conaffinity`，避免与机器人自身产生异常自碰撞。
4. 再测试夹取物体时的接触稳定性。
5. 如果出现接触抖动，再调小 collision geom 尺寸，或调整 `solref` / `solimp` / friction。

当前 XML 修复的核心结论是：

```text
Dex1 的安装方式参考官方 G1 + Dex1 XML；
G1 主体尽量沿用 dex3 稳定模型；
Dex1 视觉 mesh 和碰撞 mesh 必须区分；
红框里的多余部件来自 dex1_col_* 碰撞 mesh 的可见渲染。
```
