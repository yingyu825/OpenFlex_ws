# openarmx_head_vision_h264

OpenArmX head vision ROS 2 package. Currently used to convert ROS image topics into a 2D video stream receivable by the Pico VR application.

Current VR video protocol:

- Transport: UDP
- Handshake: VR side periodically sends `OARH`
- Video packets: ROS side sends `OAR3`
- Encoding: Default H.264, wire codec id `1`; can switch to HEVC via `video_codec:=hevc`, wire codec id `2`
- Default port: `5600`
- Currently only forwards 2D color images; `enable_depth` only affects the camera/source node, VR adapter remains color-only

The package name is still `openarmx_head_vision_h264`, but the current forwarder is no longer the old H.264/TCP implementation; it uses `OAR3 + UDP` with H.264 as the default video codec.

## Nodes

### camera_stream_source

Purpose: Forward upstream camera image topics to unified `/vision/*` topics.

Default input:

- Color image: `/camera/color/image_raw`
- Color camera info: `/camera/color/camera_info`
- Depth image: `/camera/depth/image_raw`
- Depth camera info: `/camera/depth/camera_info`

Default output:

- Color image: `/vision/color/image_raw`
- Color camera info: `/vision/color/camera_info`
- Depth image: `/vision/depth/image_raw`
- Depth camera info: `/vision/depth/camera_info`

### vr_video_forwarder

Purpose: Subscribe to a ROS `sensor_msgs/msg/Image` color image topic, encode it as H.264 or HEVC, and send it in the `OAR3` UDP chunked format required by the VR client.

Default subscription:

- `/image_input`

Common remap:

```bash
-r /image_input:=/vision/color/image_raw
```

The forwarder only starts encoding and sending after receiving a VR-side `OARH` hello, avoiding wasted encoding resources when no client is connected.

## Build

```bash
cd /home/openarmx/openflex_all/openflex_ws
colcon build --packages-select openarmx_head_vision_h264
source install/setup.bash
```

## Launch

### 1. Launch D435i camera, source node, and VR forwarder

Full launch for sending head D435i images to VR:

```bash
source /home/openarmx/openflex_all/openflex_ws/install/setup.bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py
```

Common parameters:

```bash
ros2 launch openarmx_head_vision_h264 d435i_vr.launch.py \
  config_mode:=balanced \
  udp_port:=5600 \
  vr_fps:=20 \
  video_bitrate_kbps:=4000 \
  keyframe_interval:=30 \
  flip_vertical:=true \
  flip_horizontal:=false
```

`config_mode` options:

- `balanced`: 1280x720 camera, 20fps VR, 4000kbps
- `high_quality`: 1280x720 camera, 25fps VR, 6000kbps
- `low_latency`: 640x480 camera, 25fps VR, 2500kbps
- `bandwidth_saving`: 640x480 camera, 15fps VR, 1500kbps
- `custom`: Use manual parameters `color_width/color_height/color_fps/vr_fps/video_bitrate_kbps`

### 2. Launch D435i camera and source node only

If you only need to standardize camera output to `/vision/*`:

```bash
source /home/openarmx/openflex_all/openflex_ws/install/setup.bash
ros2 launch openarmx_head_vision_h264 d435i_source.launch.py
```

### 3. Launch VR forwarder only

If another node is already publishing image topics, use this launch to forward directly:

```bash
source /home/openarmx/openflex_all/openflex_ws/install/setup.bash
ros2 launch openarmx_head_vision_h264 vr_forwarder_only.launch.py \
  image_topic:=/vision/color/image_raw \
  udp_port:=5600
```

Forward from another camera topic:

```bash
ros2 launch openarmx_head_vision_h264 vr_forwarder_only.launch.py \
  image_topic:=/camera/color/image_raw \
  vr_fps:=20 \
  video_bitrate_kbps:=4000 \
  udp_port:=5600
```

### 4. Direct ros2 run

```bash
source /home/openarmx/openflex_all/openflex_ws/install/setup.bash
ros2 run openarmx_head_vision_h264 vr_video_forwarder --ros-args \
  -p target_fps:=20 \
  -p video_bitrate_kbps:=4000 \
  -p keyframe_interval:=30 \
  -p udp_host:=0.0.0.0 \
  -p udp_port:=5600 \
  -p flip_vertical:=true \
  -p flip_horizontal:=false \
  -r /image_input:=/vision/color/image_raw
```

## Parameters

### vr_video_forwarder

| Parameter | Default | Description |
|-----------|---------|-------------|
| `target_fps` | `20` | Target FPS sent to VR |
| `video_bitrate_kbps` | `4000` | Video target bitrate (kbps) |
| `keyframe_interval` | `30` | Keyframe interval (frames) |
| `video_codec` | `h264` | OAR3 video codec: `h264` or `hevc` |
| `udp_host` | `""` | UDP bind address; falls back to `tcp_host` if empty |
| `udp_port` | `-1` | UDP port; falls back to `tcp_port` if <= 0 |
| `tcp_host` | `0.0.0.0` | Legacy parameter name, actual protocol is UDP |
| `tcp_port` | `5600` | Legacy parameter name, actual protocol is UDP |
| `max_queue_size` | `1` | Compatibility parameter; forwarder uses latest-frame mode |
| `flip_vertical` | `false` | Flip image vertically before encoding |
| `flip_horizontal` | `false` | Flip image horizontally before encoding |
| `enable_stats` | `true` | Print statistics |
| `stats_interval` | `5.0` | Statistics print interval (seconds) |
| `enable_depth` | `false` | Launch compatibility parameter; VR adapter only sends 2D color |

### d435i_vr.launch.py

| Parameter | Default | Description |
|-----------|---------|-------------|
| `config_mode` | `balanced` | Preset mode: `balanced/high_quality/low_latency/bandwidth_saving/custom` |
| `serial_number` | `254322074559` | D435i serial number; empty for auto-select |
| `enable_depth` | `false` | Enable depth stream |
| `enable_imu` | `false` | Enable IMU |
| `color_width` | `1280` | Custom mode color width |
| `color_height` | `720` | Custom mode color height |
| `color_fps` | `30` | Custom mode color FPS |
| `vr_fps` | `20` | Custom mode VR target FPS |
| `video_bitrate_kbps` | `4000` | Custom mode video bitrate |
| `udp_port` | `-1` | VR UDP port; defaults to `tcp_port=5600` |
| `udp_host` | `""` | UDP bind address; defaults to `tcp_host=0.0.0.0` |

## VR Client Connection Requirements

The VR application must point its video stream endpoint to the ROS host IP and port:

- IP: The host IP running the ROS forwarder
- Port: Default `5600`

The VR side will first send an `OARH` hello to this port. Once received, the ROS side logs:

```text
VR UDP client registered from <vr_ip>:<vr_port>
```

After that, statistics should show `Hellos`, `Encoded`, `Sent`, `Packets` increasing.

## Log Diagnostics

Normal startup of `vr_video_forwarder` prints:

```text
VR Video Forwarder (H264/OAR3 UDP) started
UDP endpoint: 0.0.0.0:5600
Protocol: OAR3 over RTP-like UDP chunks, codec=H264
```

After VR hello received:

```text
VR UDP client registered from ...
```

With image input and active sending:

```text
Stats: Received=... Encoded=... Sent=... Packets=... Hellos=... Client=True
```

## Troubleshooting

### VR shows no video

Check if the forwarder received a hello:

```bash
ros2 launch openarmx_head_vision_h264 vr_forwarder_only.launch.py image_topic:=/vision/color/image_raw
```

If `Hellos=0` or `Client=False`, the VR side IP/port is likely wrong, or the network is unreachable. Confirm the VR app connects to the ROS host IP on port `5600` (or your specified `udp_port`).

### Received increases but Encoded/Sent do not

Confirm a VR hello was received. The forwarder only encodes and sends when a VR hello was received within the last 3 seconds.

### Received not increasing

Confirm the input image topic exists:

```bash
ros2 topic list | grep image
ros2 topic hz /vision/color/image_raw
```

If only the forwarder is launched, point `image_topic` to a real image topic.

### Image is upside-down or mirrored

Use flip parameters:

```bash
flip_vertical:=true
flip_horizontal:=false
```

### x264/x265 messages in logs

Software encoders `libx264` or `libx265` may print encoder info. This does not affect functionality.

## Compatibility Notes

For backward compatibility with old scripts, the `tcp_host/tcp_port` parameter names are preserved. They are just aliases; the actual transport is UDP, not TCP.

New launch commands should use `udp_host/udp_port`.
