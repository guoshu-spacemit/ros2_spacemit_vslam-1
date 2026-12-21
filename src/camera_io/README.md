# 配置 USB 双目相机

按[项目说明](../../README.md)加载 Robot SDK 环境。默认使用
[双目相机配置](config/usb_stereo_4000x1200.json)中的 `/dev/video9` 和
[配套标定](config/0.yaml)。相机已被桌面应用或导航程序占用时，请先退出该程序。

## 确认左右目位置

4000×1200 原始画面前 160 列是元数据，其余区域是两幅 1920×1200 的图像。
`left_eye_side` 指定物理左目（Kalibr 的 `cam0`）在原始画面中的位置。
默认配置中左目位于右半幅。

| 启动参数 | 左目起始列 | 右目起始列 |
| --- | --- | --- |
| `left_eye_side:=config`（默认） | 读取 `streams.left.crop.x` | 读取 `streams.right.crop.x` |
| `left_eye_side:=right` | 2080 | 160 |
| `left_eye_side:=left` | 160 | 2080 |

单独启动相机时，在日志中检查 `left_crop_x` 和 `right_crop_x`。例如，物理左目位于左半幅时运行以下命令。

```bash
ros2 launch camera_io stereo_camera_launch.py left_eye_side:=left
```

按 `Ctrl+C` 停止采集。启动桌面应用时，也可用同一个参数同时设置相机和 LAS2 的目序。

```bash
ros2 run bringup run_mapping_desktop.sh left_eye_side:=left
```

## 更换相机或标定

复制默认 JSON，修改 `camera.device` 和两目的裁剪起点。在 `calibration.file` 中填写该相机的
Kalibr 标定文件，相对路径以 JSON 所在目录为准。修改目序时保持左右目的话题、内参和 IMU
外参与物理相机对应。将同一份标定传给桌面应用。

```bash
ros2 run bringup run_mapping_desktop.sh \
    camera_config_file:=/path/to/camera.json \
    calibration_file:=/path/to/calibration.yaml
```

录制会话保留原始 MJPEG，并在 `camera.json` 中保存实际裁剪起点。回放时使用会话中的配置。
启用 `replay_realtime:=true` 后可用 `replay_speed` 调节播放速度，默认值为 1.0。
图像和 IMU 消息仍使用录制时的时间戳。

## 检查输出

| 话题 | 内容 |
| --- | --- |
| `/camera/left/frame_desc` | 物理左目，默认 640×400 |
| `/camera/right/frame_desc` | 物理右目，默认 640×400 |
| `/camera/full/frame_desc` | 4000×1200 NV12 整帧，保留元数据和原始目序 |
| `/camera/mjpeg/frame_desc` | UVC 原始压缩帧 |
| `/camera/imu/data_raw` | 原始 IMU 采样 |

实时双目采集时，如果没有整帧订阅者，相机会跳过整帧输出。日志中的 `full_published`
记录整帧发布次数，`full_no_subscriber` 记录因无人订阅跳过的次数。
调整缓冲区时，`buffers.max_exported_pairs` 必须小于解码器输出缓冲区数量。
`buffers.decoder_buffer_count` 设为 0 时，MPP 默认使用 12 个输出缓冲区。
