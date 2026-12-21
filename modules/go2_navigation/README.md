# Go2 导航

SCAN 根据实时位姿和障碍物规划局部轨迹。使用已有地图时，PCT 从地形层析图中搜索全局路线，
SCAN 沿路线避障，控制器发布速度指令。

按[项目说明](../../README.md)安装并加载 Robot SDK 环境。
所有终端沿用底盘所在的 ROS 域。SCAN 的 DDS 通道默认跟随 `ROS_DOMAIN_ID`，未设置时使用域 0。
首次检查时请断开底盘控制输出，确认位姿、目标坐标系和速度指令符合预期后再接入底盘。

## 使用双目相机导航

按[导航桥说明](../../src/navigation_bridge/README.md#接入规划器)准备相机外参和 LAS2 模型。
以下命令列出启动参数。

```bash
ros2 launch bringup navigation_launch.py --show-args
```

| 模式 | 输入 | 默认目标 |
| --- | --- | --- |
| `profile:=local` | `model_path` 和 `bridge_config` | 在 `odom` 坐标系指定局部目标 |
| `profile:=saved_map` | 另需 `visual_map_directory`、`tomogram_file` 和地图间的坐标关系 | 在 `map` 坐标系指定全局目标 |

两种模式均通过 `/move_base_simple/goal` 接收 `geometry_msgs/msg/PoseStamped`，
集成启动入口默认通过 `/navigation/cmd_vel` 输出 `geometry_msgs/msg/Twist`。
Go2 底盘订阅 `/cmd_vel` 时，启动参数使用 `cmd_vel_topic:=/cmd_vel`，
详见[实机示例](../../src/navigation_bridge/navigation_workflow.md#5-启动已有地图导航)。
使用已有地图时，先确认 `/navigation/localization_state` 为 `LOCALIZED`，
发送目标后查看 `/navigation/global_path`。定位失效或里程计超时时，控制器会发送零速度。

## 生成 PCT 层析图

准备已配准且能看到地面的点云。PCD 需包含 `x`、`y`、`z` 字段，支持 ASCII 和未压缩的二进制格式。
将生成的 `.npz` 文件路径传给 `tomogram_file`。

```bash
ros2 run pct_global_planner pct_generate_tomogram \
    --input /path/to/map.pcd --output /path/to/site.npz --frame-id map
```

层析图、全局目标和地图中的机身位姿须使用同一坐标系。
PCT 的路径高度表示地面高度，机身离地高度由 `body_height` 指定。

## 单独使用规划器

已提供位姿和感知输入时，可单独启动规划器。此入口默认向 `/cmd_vel` 发布速度指令。
运行 `ros2 launch scan_planner real_launch.py --show-args` 查看参数。

| 启动参数 | 用途 |
| --- | --- |
| `global_planner:=none` | 在 `goal_topic` 发送局部目标 |
| `global_planner:=pct frame_id:=map tomogram_file:=/path/to/site.npz` | 使用 PCT 搜索全局路线 |
| `global_planner:=external` | 在 `initial_path_topic` 提供 `nav_msgs/msg/Path` 路线 |

用 `body_pose_topic`、`sensor_pose_topic`、`cloud_topic` 和 `depth_topic` 设置输入话题。
使用本机导航桥的共享内存时，设置 `use_navigation_shm:=true`，并确保
`navigation_shm_name` 与导航桥的 `shm_name` 一致。

直接在 C++ 工程中调用 SCAN 的用户，升级后请根据安装的头文件更新方法名并重新编译。
通过 ROS 2 接入的应用可以继续使用原有的消息类型、话题和启动参数。

各组件的来源和许可见[第三方软件与许可](THIRD_PARTY_NOTICES.md)。
