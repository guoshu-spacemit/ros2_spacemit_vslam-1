# Go2 导航的来源与许可

本目录包含不同来源的代码。下表按文件来源列出适用条款。每个 ROS 2 包的
`package.xml` 汇总包内许可，使用者应根据实际使用或分发的代码遵守相应条款。

| 代码来源 | 适用范围 | 许可和署名 |
| --- | --- | --- |
| SCAN-Planner 及其 ROS 2 移植 | 局部规划框架与 ROS 2 集成 | [Apache-2.0](LICENSE) · [原始署名](NOTICE) |
| EGO-Planner | 下文列出的规划、轨迹和优化实现 | [GPL-3.0-only](LICENSES/GPL-3.0.txt) |
| Cubes | `plan_env/src/raycast.cpp` 中的射线遍历代码和注释 | [MIT 及 Kevin Reid 署名](LICENSES/cubes_mit.txt) |
| L-BFGS | `bspline_opt/include/bspline_opt/lbfgs.h` 中的求解器 | [MIT 及作者署名](LICENSES/lbfgs_mit.txt) |
| PCT Planner 和 ROS 2 移植 | 全局规划、层析图处理和 Python 绑定 | [GPL-2.0-or-later](src/global/pct_global_planner/LICENSE) · [移植与变更说明](src/global/pct_global_planner/NOTICE) · [作者声明](src/global/pct_global_planner/vendor/pct/NOTICE) |

## SCAN 局部规划

局部规划基于 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的
[ROS 2 移植版](https://github.com/wuyi2121/SCAN-Planner/tree/d0b921c9b05a6d291d144d60882b2e0e88d2c0e0)。
原研究作者为 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin，ROS 2 移植作者为
xiaoqi371317。SpacemiT 修改了实机感知输入、路线跟随、速度控制和地图显示等部分。
上游 ROS 包的维护者为 SCAN-Planner maintainers（iszhouxin@zju.edu.cn）。
本 SDK 版本由 SpacemiT 的 robot_team 维护。

- 2026-12-19 补充变更声明和许可安装规则。
- 2026-12-20 统一命名和格式，将优化器中的变长栈数组改为 `std::vector`。
- 2026-12-21 补充 Cubes 署名，校正变更日期，更新维护者和规划器接口，调整原生 DDS 的域继承方式。

### EGO-Planner、Cubes 与 L-BFGS

SCAN 沿用了 [EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5)
的部分实现。下表相对于 `src/local/scan_planner/`，文件名对应各包的
`include/<包名>/` 与 `src/` 目录。表中同名的头文件和源文件均包含或改编了上游实现。

| 包目录 | 涉及的文件 |
| --- | --- |
| `plan_env` | `grid_map.h`、`grid_map.cpp`、`raycast.h`、`raycast.cpp` |
| `path_searching` | `dyn_a_star.h`、`dyn_a_star.cpp` |
| `traj_utils` | `polynomial_traj.h`、`polynomial_traj.cpp`、`planning_visualization.h`、`planning_visualization.cpp` |
| `bspline_opt` | `bspline_optimizer.h`、`bspline_optimizer.cpp`、`gradient_descent_optimizer.h`、`gradient_descent_optimizer.cpp`、`uniform_bspline.h`、`uniform_bspline.cpp` |
| `plan_manage` | `plan_container.h`、`planner_manager.h`、`planner_manager.cpp`、`scan_replan_fsm.h`、`scan_replan_fsm.cpp` |

SCAN 的 `Bspline.msg` 和 `DataDisp.msg` 沿用
[EGO-Planner 的消息字段](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5/src/planner/plan_manage/msg)，
由 SCAN 移植版提供 ROS 2 定义。

`plan_env/src/raycast.cpp` 经 EGO-Planner 沿用 Kevin Reid 的
[Cubes 射线遍历实现和注释](https://github.com/kpreid/cubes/blob/c5e61fa22cb7f9ba03cd9f22e5327d738ec93969/world.js#L318-L382)。
相关部分保留[原始 MIT 声明](https://github.com/kpreid/cubes/blob/c5e61fa22cb7f9ba03cd9f22e5327d738ec93969/README.md#license)。

`lbfgs.h` 随 SCAN 导入，保留 [LBFGS-Lite 对照版本](https://github.com/ZJU-FAST-Lab/LBFGS-Lite/tree/8471cd5b4b799835834ec4a0491441711f3cd36c)
中 Jorge Nocedal、Naoaki Okazaki 和 Zhepei Wang 的 MIT 许可及署名。
[EGO-Planner 的许可说明](https://github.com/ZJU-FAST-Lab/ego-planner#license)列出了商业咨询方式。

### 发布规划器

本项目构建的 `scan_planner_node` 包含上述地图、搜索、优化和轨迹实现。
`closed_loop_controller` 使用其中的 `UniformBspline`。这两个程序整体按 GPLv3 分发。
复制和修改原始文件时，保留相应的版权、Apache-2.0、MIT 和 GPL 声明。
单独分发某个库或构建其他组合程序时，应核对实际纳入的实现及其许可。

## PCT 全局规划

[原始 PCT Planner](https://github.com/byangw/PCT_planner) 的作者为 Bowen Yang 和 Jie Cheng。
本包采用 [PCT-SCAN-ROS2 固定版本](https://github.com/yagami-light7/PCT-SCAN-ROS2/tree/1cf45a1c12ca785ce533293302be09d51daf0ccb)
中的多层 A*、高程地图和 CPU 层析图处理代码。另见
[PCT ROS 2 移植版本](https://github.com/2473o/PCT_planner/tree/feat/ros2pkg)。
原作者允许按 GPL 第 2 版或后续版本分发，并请商业用户按
[项目说明](https://github.com/byangw/PCT_planner#license)联系作者。

`_native` 扩展使用外部 pybind11 和 Eigen 头文件。SDK 已附
[pybind11 的 BSD-3-Clause 许可](src/global/pct_global_planner/pybind11_bsd.txt)，
对应 [2.11.1](https://github.com/pybind/pybind11/blob/v2.11.1/LICENSE) 和
[3.0.1](https://github.com/pybind/pybind11/blob/v3.0.1/LICENSE) 使用的相同文本。
发布二进制文件时请核对实际依赖版本，保留相关声明，并为使用的 Eigen MPL-2.0 部分提供
匹配的源码或获取说明，包括发行版补丁。上游源码见 [Eigen 版本列表](https://gitlab.com/libeigen/eigen/-/tags)。

## 进程接口与交付

- PCT 与 SCAN 分别运行，通过 `nav_msgs/msg/Path` 传递全局路线。
  SCAN 也能在没有 PCT 的情况下独立规划，或接收外部路线。
- 集成启动时，导航桥通过共享内存把位姿和点云传给 SCAN，读写端须使用相同的版本、记录布局和同步方式。
  单独启动 SCAN 时，也可改用外部 ROS 2 话题作为输入。分发组合系统时应一并核对相关代码和接口。
- 分发 GPL 程序的可执行文件时，请按适用的 GPL 版本提供对应源码、接口定义及构建和安装脚本，
  并保留许可与变更声明。涉及预装设备时还应核对 GPLv3 第 6 条有关安装信息的适用条件。
