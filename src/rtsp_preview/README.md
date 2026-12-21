# 在 K3 上预览 RTSP 和 WebRTC 视频

按[项目说明](../../README.md)安装并加载 Robot SDK 环境。在板端的各个终端使用同一个账号和
`ROS_DOMAIN_ID`。如果桌面应用或导航程序已经在发布相机画面，可以直接使用该视频源。

## 播放左目画面

如果相机尚未启动，先在板端运行以下命令。

```bash
ros2 launch camera_io stereo_camera_launch.py fps:=30
```

在另一个板端终端启动 RTSP 服务。默认输入为 `/camera/left/frame_desc`，编码为 H.264。

```bash
ros2 launch rtsp_preview rtsp_preview_launch.py
```

在同一网络的电脑上用播放器打开 RTSP 地址。下面以 FFplay 为例，将 `<board-ip>`
替换为 K3 的实际地址。

```bash
ffplay -rtsp_transport tcp -fflags nobuffer -flags low_delay 'rtsp://<board-ip>:8554/live'
```

按 `Ctrl+C` 停止预览。重新启动相机或切换输入分辨率后，播放器可能需要重新连接。

## 叠加 VIO 轨迹

启动 VIO 后，停止上面的预览服务，再运行以下命令。画布显示相机画面、CPU 负载和 VIO 轨迹，
并通过本地套接字接收触摸事件。

```bash
ros2 launch rtsp_preview rtsp_preview_launch.py \
    width:=1280 height:=720 bottom_left_canvas:=true cpu_load_panel:=true \
    vio_trajectory_panel:=true trajectory_touch_socket:="$HOME/rtsp_preview.sock"
```

## 叠加导航地图和双目深度

在[已有地图导航](../navigation_bridge/navigation_workflow.md#5-启动已有地图导航)
示例中，定义好 `nav_args` 后、执行 `ros2 launch` 前，追加下面的启动参数。
这样板端屏幕关闭时也会发布 LAS2 视差图。已启用这些参数时直接复用当前导航进程。
先停止其他占用 8554 端口的预览程序。

```bash
nav_args+=(publish_las2_preview:=true las2_preview_visualization:=disparity
    las2_preview_disparity_max:=64.0)
```

以下命令在不同终端中执行。各终端都需先加载与导航相同的 SDK 和 ROS 环境，
将 `root`、`site` 换成实际的应用目录和场地目录。

```bash
root="$HOME/spacemit_vslam"
site="$root/maps/room"
```

### 1. 发布静态地图

在第一个预览终端执行。PCD 必须已配准到 `map`，支持 ASCII 和非压缩二进制。
如有参考轨迹，将包含 `x,y,z` 三列的关键帧 CSV 放在 `$site/display/map_keyframes.csv`。
各列使用 `map` 坐标，单位为米，按行顺序连线。显示脚本不执行坐标变换。

```bash
map_args=(--pcd-file "$site/planning/map.pcd")
if [[ -f "$site/display/map_keyframes.csv" ]]; then
    map_args+=(--reference-pose-file "$site/display/map_keyframes.csv")
fi
ros2 run rtsp_preview navigation_map_display.py "${map_args[@]}" --check-only
ros2 run rtsp_preview navigation_map_display.py "${map_args[@]}"
```

`--check-only` 打印有效点数和参考位置数量，不启动 ROS 节点。确认内容正确后，
保持第二条 ROS 命令运行，后连接的 RViz 和预览节点也能收到底图。大点云可追加
`--cloud-max-points 300000` 限制显示点数。此参数不改变 PCT 规划地图。

### 2. 启动导航画布

在第二个预览终端执行。使用导航节点同一份安装外参，按相机实际帧率调整
`fps` 和 `gop`。该示例通过 `/left` 输出 H.264，触摸套接字供下节网关使用。

```bash
ros2 launch rtsp_preview rtsp_preview_launch.py \
    width:=1280 height:=720 fps:=30 gop:=30 \
    bottom_left_canvas:=true cpu_load_panel:=true navigation_panel:=true \
    bridge_config:="$root/config/stereo_navigation.yaml" \
    las2_preview_topic:=/las2/preview/frame_desc \
    trajectory_touch_socket:="$HOME/rtsp_preview.sock" \
    rtsp_url:=rtsp://0.0.0.0:8554/left
```

局域网播放器地址为 `rtsp://<board-ip>:8554/left`。导航地图画布至少需要
960×480 像素。导航和轨迹面板需要板端硬件 EGL 和 GLES 3 驱动，支持无窗口的
EGL 设备枚举。若报告 `EGL device platform` 或 `llvmpipe`，请检查板端
GPU 设备权限和与镜像匹配的硬件驱动。可先用本页第一节单独验证相机和硬件编码。

使用 Bianbu 4.0 的 K3 PowerVR 镜像时，可先检查图形软件包。以下命令仅模拟安装。
若预览正常则无需更改驱动。缺少用户态驱动时，先确认软件包和当前板级镜像配套，
再通过镜像的软件包管理器安装。其他平台请使用其配套的 EGL 实现。

```bash
apt-cache policy img-gpu-powervr libegl-pvr0 libgbm1-pvr libgl1-pvr-dri libglapi-pvr
apt-get -s --no-install-recommends install libegl-pvr0 libgbm1-pvr libgl1-pvr-dri libglapi-pvr
```

| 画面 | 所需话题 |
| --- | --- |
| 双目视差 | `/las2/preview/frame_desc` |
| VIO 轨迹 | `/vio/pose/image` 和 `/vio/gravity` |
| CPU 面板中的跟踪频率 | `/vio/tracking_mode` |
| 特征点（另加 `feature_overlay_enabled:=true`） | `/vio/features` |
| 导航地图和定位状态 | `/navigation/map_cloud`、`/grid_map/occupancy`、`/navigation/localization_state` |
| 地图中的机身轨迹 | `/tf`、`/tf_static` 提供的 `map` 到 `base_link` 变换 |
| RViz 关键帧参考轨迹和定位标记 | `/navigation/reference_path`、`/navigation/localization_marker` |

RViz 的 Fixed Frame 设为 `map`。将静态点云和参考轨迹显示项的可靠性设为 Reliable，
持久性设为 Transient Local。参考轨迹表示建图时的位置，导航实际路线见
`/navigation/global_path`。定位标记跟随 `base_link`，状态中断 2 秒后消失。

## 通过 WebRTC 播放

按[项目说明](../../README.md)编译安装可选的 WebRTC 网关后，保持上述预览运行。
在第三个板端终端启动网关。网关需要 H.264 视频，`-touch-socket` 路径须与预览节点一致。
以下命令使用导航画布。只运行 VIO 轨迹示例时，将 `/left` 替换为 `/live`。

```bash
gateway="$(ros2 pkg prefix rtsp_preview)/bin/rtsp-preview-webrtc-gateway"
"$gateway" -listen 0.0.0.0:8890 \
    -rtsp rtsp://127.0.0.1:8554/left -touch-socket "$HOME/rtsp_preview.sock"
```

在支持 WHEP 的播放器里填写 `http://<board-ip>:8890/whep`。该地址用于信令协商，
直接在浏览器地址栏打开无法播放视频。支持 `touch` 数据通道的客户端可在面板区域拖动，
水平拖动改变方向，垂直拖动改变俯仰角。触摸操作仅改变视角，导航目标由 RViz 单独发送。

- 收到 HTTP 409 时，先断开已连接的观看端。网关同时只支持一个观看端。
- 收到 HTTP 503 时，先确认 RTSP 已能解码 H.264，并检查触摸套接字路径和访问权限。
- 有多个网口时，可用 `-ice-ip` 指定客户端能访问的板端 IP。

## 调整视频参数

将参数追加到 `ros2 launch rtsp_preview rtsp_preview_launch.py` 命令后。
使用 `--show-args` 查看完整参数列表。

| 参数 | 默认值 | 用法 |
| --- | --- | --- |
| `input_topic` | `/camera/left/frame_desc` | 选择板端 NV12 视频描述符话题 |
| `rtsp_url` | `rtsp://0.0.0.0:8554/live` | 更换端口或路径时同步修改播放器和网关地址 |
| `width`、`height` | 均为 0 | 自动采用首帧尺寸。启用画布时两者须为正偶数 |
| `codec` | `h264` | 仅使用 RTSP 时也可选 `h265` |
| `fps`、`gop` | 均为 30 | 按输入帧率设置。60 FPS 时可用 `fps:=60 gop:=60` |
| `bitrate` | `4000000` | 编码码率，单位为 bit/s |
| `venc_channel`、`mux_channel` | 均为 0 | 多路并发时为每路选择空闲通道 |
