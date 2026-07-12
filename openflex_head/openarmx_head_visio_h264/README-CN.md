# OpenArmX 头部视觉使用说明

本包用于把 RealSense D435/D435i 相机画面发送到 Pico VR。正常情况下只需要启动一个 launch 文件。

## 1. 准备

确认已经连接：

- RealSense D435/D435i 相机
- Pico VR 与电脑在同一网络

进入工作区并加载环境：

```bash
cd /home/openarmx/openflex_all/openflex_ws
source install/setup.bash
```

如果刚修改过代码或首次使用，先编译：

```bash
colcon build --packages-select openarmx_head_vision_h264
source install/setup.bash
```

## 2. 启动相机和 VR 视频

默认会自动选择已连接的 RealSense 相机，不需要填写相机 ID：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py
```

默认模式使用 640x480 彩色图像，优先保证画面流畅。

VR 端填写：

- IP：运行上述命令的电脑 IP
- Port：`5600`

电脑 IP 可以用下面命令查看：

```bash
hostname -I
```

## 3. 指定相机 ID

只有在一台电脑连接了多个 RealSense 相机，或者自动选择失败时，才需要指定相机 ID。

查看相机 ID：

```bash
rs-enumerate-devices -s
```

输出中的 `Serial Number` 就是相机 ID，例如：

```text
Device Name                   Serial Number
Intel RealSense D435          150622072782
```

指定相机启动：

```bash
 ty6g``

ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py serial_number:=150622072782 \
    config_mode:=custom \
    color_width:=1280 \
    color_height:=720 \
    color_fps:=30

## 4. 常用启动模式

默认模式：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py
```

低延迟模式，和默认模式相同：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py config_mode:=low_latency
```

低带宽模式：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py config_mode:=bandwidth_saving
```

只启动相机话题，不发送到 VR：

```bash
ros2 launch openarmx_head_vision_h264 d435i_source.launch.py
```

## 5. 正常日志

启动后应看到类似日志：

```text
VR Video Forwarder (H264/OAR3 UDP) started
UDP endpoint: 0.0.0.0:5600
Protocol: OAR3 over RTP-like UDP chunks, codec=H264
```

VR 连接成功后应看到：

```text
VR UDP client registered from ...
Stats: Received=... Encoded=... Sent=... Hellos=... Client=True
```

## 6. 常见问题

### VR 一直等待首帧

先确认 VR 端填写的是电脑 IP，不是 VR 自己的 IP。

再确认端口是 `5600`。

如果日志里一直是：

```text
Hellos=0
Client=False
```

说明 VR 没有连到这台电脑。

### 没有相机画面

检查相机是否识别：

```bash
rs-enumerate-devices -s
```

检查 ROS 图像话题：

```bash
ros2 topic hz /vision/color/image_raw
```

### 画面很卡

先检查相机 USB 连接：

```bash
rs-enumerate-devices | grep "Usb Type Descriptor"
```

如果显示 `2.1`，说明相机当前接在 USB2 速度上，高分辨率会很卡。请换 USB3 接口或 USB3 数据线。

也可以先使用低带宽模式：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py config_mode:=bandwidth_saving
```

### 画面方向不对

默认已经开启垂直翻转。如果现场画面方向仍不对，可以按需调整：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py flip_vertical:=false
```

或：

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py flip_horizontal:=true
```
