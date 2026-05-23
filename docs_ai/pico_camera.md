# PICO 中显示 SONIC 仿真 ego/wrist 相机画面

本文记录本次会话里围绕“在 PICO 设备中显示 SONIC 仿真相机画面，并用于遥操作视觉反馈”的方案、改动和注意事项。

## 目标

遥操作时，操作者戴着 PICO，不希望只在 PC 端通过：

```bash
python gear_sonic/scripts/run_camera_viewer.py \
  --camera-host localhost \
  --camera-port 5555
```

看 OpenCV 窗口，而是希望在 PICO 的 XRoboToolkit Remote Vision 页面里看到仿真里的相机画面。

最终目标画面：

```text
        ego_view
left_wrist    right_wrist
```

即三个相机画面，ego 在中间/上方，两个 wrist 在左右，按“品”字形排布。

## 基本链路

SONIC 仿真相机通过 ZMQ 发布：

```text
SONIC sim camera server
  tcp://localhost:5555
    images:
      ego_view
      left_wrist
      right_wrist
```

PC 端读取这个 ZMQ 相机流，再转成 PICO 能显示的格式：

```text
SONIC ZMQ camera stream
  -> PC bridge/sender
  -> PICO XRoboToolkit Remote Vision
```

## 两条实现路线

### 路线 A：HTTP JPEG + Unity RawImage

仓库已有轻量桥接脚本：

```bash
python gear_sonic/scripts/run_pico_camera_bridge.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --http-port 8088
```

它暴露：

```text
http://<PC-IP>:8088/latest.jpg
http://<PC-IP>:8088/status.json
```

Unity 端用 `tools/pico_camera_test_apk/SonicCameraPreview.cs` 周期性拉取 `latest.jpg`，更新 `RawImage.texture`。

优点：

- 改动小。
- 便于快速验证网络、相机和 PICO 显示。

缺点：

- 本质是 JPEG 轮询，不是原生低延迟视频流。
- 10-20 FPS 比较现实。
- 不适合长期依赖视觉做精细遥操作。

### 路线 B：XRoboToolkit 原生 Remote Vision

XRoboToolkit PICO 端已有 `Remote Vision -> ZEDMINI -> Listen` 入口。为了复用它，在 SONIC 仓库中新增了：

```text
gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py
```

这个脚本模拟 XRoboToolkit ZEDMINI sender：

1. 监听 PICO 端发来的 `OPEN_CAMERA` 控制请求，默认端口 `13579`。
2. 从 SONIC 仿真相机 `localhost:5555` 读取 `ego_view/left_wrist/right_wrist`。
3. 组合成目标布局。
4. 用 PyAV/libx264 编码 H.264。
5. 按 XRoboToolkit 的 TCP length-prefixed H.264 数据格式发回 PICO。

启动方式：

```bash
source .venv_data_collection/bin/activate

python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579
```

PICO 端操作：

```text
Remote Vision -> ZEDMINI -> Listen -> 输入 PC 的局域网 IP
```

不要输入 `localhost` 或 `0.0.0.0`。PICO 里的 `localhost` 是 PICO 自己，不是 PC。

## 新增 sender 的关键参数

### 单路相机

```bash
--camera-name ego_view
--camera-name left_wrist
--camera-name right_wrist
```

### 三相机拼图

```bash
--camera-name all
```

当前布局为：

```text
        ego_view
left_wrist    right_wrist
```

### Remote Vision render_mode 补偿

XRoboToolkit PICO 端可能会在 A/B 组合键后切换 Remote Vision 的 `render_mode`，导致同一帧视频被以 mono / side-by-side / stereo 方式解释，画面出现裁剪、重复或布局变化。

sender 中提供了：

```bash
--stereo-mode auto
--duplicate-render-modes <mode-list>
```

默认：

```text
--stereo-mode auto
--duplicate-render-modes ""
```

也就是默认保持单份三画面，不复制成六个。

如果按 A+B 后终端出现：

```text
OPEN_CAMERA ... render_mode=2
```

并且该模式下 PICO 需要 side-by-side 补偿，可重启 sender：

```bash
python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579 \
  --duplicate-render-modes 2
```

多个模式用逗号：

```bash
--duplicate-render-modes 1,2
```

### 强制编码尺寸

如需测试固定编码尺寸：

```bash
--output-width 2560
--output-height 720
```

一般不需要设置，默认使用 PICO `OPEN_CAMERA` 请求里的尺寸。

## 仿真端 wrist 相机条件

SONIC 仿真默认会发布 `ego_view`。在当前代码中，`left_wrist/right_wrist` 只有在 `HAND_TYPE == "dex1"` 时自动加入。

因此运行仿真时建议使用 dex1：

```bash
python gear_sonic/scripts/run_sim_loop.py \
  --gripper-type dex1 \
  ...
```

验证相机流：

```bash
source .venv_data_collection/bin/activate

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

## XRoboToolkit Unity Client 改动

Unity 工程路径：

```text
/media/wp/新加卷1/yuelk_project/ATEC/XRoboToolkit-Unity-Client
```

目标：

- 不覆盖官方原版 APK。
- 生成一个可并存安装的测试版 APK。
- 禁止 Remote Vision 中右手 B 键导致相机显示变化。
- 调大 PICO 页面里的 Remote Vision 显示区域。

### 1. 禁用 B 键切 near clip

文件：

```text
Assets/Scripts/Li/toggle-objects-script.cs
```

原逻辑在 Remote Camera Window 激活时监听右手 B 键：

```csharp
CommonUsages.secondaryButton
```

并在两个 camera 之间切换 `nearClipPlane`。这会导致按 A+B 进行遥操作模式切换时，B 键同时改变 Remote Vision 的显示/裁剪效果。

新增开关：

```csharp
[Header("Input")]
[SerializeField] private bool allowBButtonClipToggle = false;
```

并在 `Update()` 开头返回：

```csharp
if (!allowBButtonClipToggle) return;
```

默认禁用这个 B 键相机裁剪切换。

### 2. 固定 Remote Vision 请求 render mode

文件：

```text
Assets/Scripts/UI/UICameraCtrl.cs
```

新增常量：

```csharp
private const int FixedRemoteVisionRenderMode = 2; // PXRCapture_RenderMode_3D
```

发送 `OPEN_CAMERA` 请求时使用固定值：

```csharp
var customConfig = CameraRequestSerializer.FromCameraParameters(
    camPara,
    0,
    FixedRemoteVisionRenderMode,
    VideoSourceConfigManager.Instance.CurrentVideoSource.camera,
    localIP,
    streamingPort);
```

### 3. 改包名和应用名，避免覆盖原版

文件：

```text
ProjectSettings/ProjectSettings.asset
Assets/Resources/PicoSdkPCConfig.json
```

改为：

```text
App name: XRoboToolkit SONIC
Package:  com.xrobotoolkit.client.sonic
Version:  1.1.2
Code:     2
```

这样 PICO 上可与官方原版并存：

```text
原版:   com.xrobotoolkit.client
测试版: com.xrobotoolkit.client.sonic
```

### 4. 调大 PICO 页面显示区域

文件：

```text
Assets/StreamingAssets/video_source.yml
```

当前用于 SONIC 的入口是 `ZEDMINI`，显示区域由：

```yaml
RawImageRectSize: "600x168.75"
```

调大为：

```yaml
RawImageRectSize: "900x253.125"
```

比例保持 16:9，相当于 1.5 倍面积尺寸。

注意：XRoboToolkit 会在 Android build 中优先从 `Application.persistentDataPath/video_source.yml` 读取配置。如果已经安装过同包名测试 APK，旧配置可能已经被复制到 persistent data，导致 StreamingAssets 中的新尺寸不生效。

因此安装新测试 APK 前建议：

```bash
adb uninstall com.xrobotoolkit.client.sonic
```

再安装新 APK。

## 构建测试 APK

本机未找到 Unity 可执行文件，因此本次只完成源码修改，未直接生成 APK。

Unity 工程版本：

```text
2022.3.16f1
```

可用 Unity 打开：

```text
/media/wp/新加卷1/yuelk_project/ATEC/XRoboToolkit-Unity-Client
```

然后 Build Android APK。

命令行构建示例：

```bash
/path/to/Unity \
  -batchmode -nographics -buildTarget android \
  -projectPath /media/wp/新加卷1/yuelk_project/ATEC/XRoboToolkit-Unity-Client \
  -executeMethod ProjectBuild.BuildForAndroid \
  productName="XRoboToolkit SONIC" \
  outputPath=/media/wp/新加卷1/yuelk_project/ATEC/XRoboToolkit-Unity-Client/Builds/Android/XRoboToolkit-SONIC.apk \
  version=1.1.2 \
  versionCode=2 \
  -logFile build-sonic.log \
  -quit
```

安装：

```bash
adb install <built-apk>
```

如果已装过同包名测试版：

```bash
adb uninstall com.xrobotoolkit.client.sonic
adb install <built-apk>
```

## 原版 APK 能否在 PC 端直接改

不能直接通过 PC 端 Python sender 修改已经安装在 PICO 里的原版 APK 页面尺寸或按钮逻辑。

PC 端 sender 只能控制：

- 视频内容如何拼接。
- 编码分辨率。
- FPS / bitrate。
- 是否对某些 render mode 做 side-by-side 补偿。

PICO 页面中 Remote Vision 窗口多大、B 键是否改变视角、视频纹理如何解释，属于 Unity 客户端逻辑，需要：

1. 修改 Unity 工程源码。
2. 重新打 APK。
3. 安装到 PICO。

如果包名保持 `com.xrobotoolkit.client`，会覆盖官方原版。

如果包名改为 `com.xrobotoolkit.client.sonic`，可以和官方原版并存。

## 典型启动流程

### 1. 启动仿真

```bash
python gear_sonic/scripts/run_sim_loop.py \
  --gripper-type dex1 \
  ...
```

### 2. 启动 XRoboToolkit Remote Vision sender

```bash
source .venv_data_collection/bin/activate

python gear_sonic/scripts/run_xrobotoolkit_sim_video_sender.py \
  --camera-host localhost \
  --camera-port 5555 \
  --camera-name all \
  --listen 0.0.0.0:13579
```

### 3. PICO 中连接

在 `XRoboToolkit SONIC` 测试 APK 中：

```text
Remote Vision -> ZEDMINI -> Listen -> 输入 PC IP
```

连接成功后 sender 终端应出现：

```text
Control connection from <PICO-IP>:<port>
Received control command: OPEN_CAMERA
OPEN_CAMERA camera=ZED target=<PICO-IP>:12345 size=2560x720 fps=60 bitrate=4000000 render_mode=<n>
Streaming H.264 to PICO at <PICO-IP>:12345
```

## 常见问题

### PICO 中显示 6 个画面

原因：底层视频被打包成 side-by-side，PICO 又按整体显示，导致三画面重复成两份。

处理：

- 默认使用 `--stereo-mode auto` 且 `--duplicate-render-modes ""`，保持单份三画面。
- 不要显式传 `--stereo-mode duplicate`，除非确认该 render mode 需要补偿。

### A+B 后画面布局变化

可能原因：

1. XRoboToolkit Remote Vision 的 B 键逻辑改变相机裁剪或显示模式。
2. PICO 切换了 `render_mode`，导致同一纹理被不同方式解释。

已做处理：

- Unity 测试版中禁用了 B 键 near clip 切换。
- sender 中支持 `--duplicate-render-modes` 针对特定 render mode 补偿。

如果仍有变化，记录终端：

```text
OPEN_CAMERA ... render_mode=?
Using layout mode=...
```

再根据 mode 选择是否加入：

```bash
--duplicate-render-modes <mode>
```

### PICO 页面尺寸没有变大

可能原因：同包名 APK 之前已经复制了旧的 `video_source.yml` 到 persistent data。

处理：

```bash
adb uninstall com.xrobotoolkit.client.sonic
adb install <new-apk>
```

或手动清理该 app 的数据。

### 只有 ego，没有 wrist

检查仿真是否发布 wrist 相机：

```bash
python gear_sonic/scripts/run_camera_viewer.py \
  --camera-host localhost \
  --camera-port 5555
```

如果没有 `left_wrist/right_wrist`，确认仿真使用了 dex1：

```bash
--gripper-type dex1
```
