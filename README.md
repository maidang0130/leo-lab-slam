# LEO 移动机器人导航与视觉定位

[直接跑示例](#不接小车复现一次跳变) · [编译 ROS 2](#编译-ros-2-示例) · [系统架构](#系统架构) · [我负责的部分](#我负责的部分) · [测试](#自动化测试) · [故障和性能](#调试记录)

我在实验室的 LEO 上做了两件事。先让小车在保存过的地图上走到指定位置，再检查 Astra Pro 算出的相机位姿，能不能及时、稳定地用在底盘导航上。

**实车走到了 1.20 m 的空地目标。** 从起步到 `SUCCEEDED` 用了 16.72 s，最后一条导航反馈离目标 3.79 cm，轮式里程计净位移 1.149 m，末帧线速度和角速度都为零。3.79 cm 是导航反馈与目标的差值，现场没有独立测量的真实终点误差。

这次开车用的是 **AMCL**。笔记本同时运行 [SQA-SLAM](https://github.com/maidang0130/sqa-slam-project)，运动期间收到 75 条视觉位姿，延迟中位数 212.7 ms。视觉直接参与导航、同一路线放纸箱绕行、到位抓取还要上车验证。

![LEO 1.20 米空地目标的导航反馈轨迹和轮式里程计速度回放](docs/leo-route.gif)

*实机录包，2 倍速。* 上图把第一次导航反馈设为原点，朝向目标的方向为横轴。下图是里程计线速度。约 12 秒时反馈位置越过目标，随后出现负速度，小车向后调整。图中未使用实验室地图或现场影像。

## 不接小车，复现一次跳变

下载解压后在仓库根目录运行，只需要 Python 3.8 以上版本。也可以直接克隆。

```bash
git clone https://github.com/maidang0130/leo-lab-slam.git
cd leo-lab-slam
python3 examples/check_poses.py
```

Windows 可以用 `py -3 examples/check_poses.py`。预期输出为

```text
46 poses | max step 0.287009 m | 14 -> 14.2 s
```

[这份 CSV](examples/gazebo_poses.csv) 来自一次 Gazebo 运动包回放，包含 `slam_world` 中的相机位姿，时间戳单位为纳秒，位置单位为米，四元数按 xyzw 排列。脚本计算每两帧之间的三维平移距离。换成自己的同格式数据时，把文件路径放在命令末尾。

这次相机每 0.2 s 输出一次，除最大跳变外，其他相邻帧的位移都小于 2.4 cm。这里能复查当时的输出；从原始图像重跑 SLAM 需要文末的实验环境。

## 编译 ROS 2 示例

[leo_pose_guard](ros2/leo_pose_guard) 是独立的 C++17 功能包。它订阅 `pose`（`geometry_msgs/PoseStamped`），在 `status`（`std_msgs/String`）报告检查结果。无需厂商驱动、研究代码、Gazebo 或录包。

在装有 ROS 2 Humble 的 Ubuntu 22.04 上，从仓库根目录执行。节点用 rclcpp，回放程序用 rclpy。

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-numpy ros-humble-ament-cmake-gtest \
  ros-humble-geometry-msgs ros-humble-rclcpp ros-humble-rclpy ros-humble-rmw-cyclonedds-cpp
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2 --packages-select leo_pose_guard
source install/setup.bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 examples/ros_demo.py
```

脚本在本机启动节点，把同一份 CSV 逐帧发给它，每发一帧就核对一次返回值。最后停发，等待超时，然后关闭节点。正常会看到

```text
JUMP at 14.2 s
45 OK | 1 JUMP | 1 TIMEOUT
```

默认检查 `frame=slam_world`，单步超过 `max_step_m=0.10` 米时报告跳变。收到有效位姿后，连续 `timeout_s=1.0` 秒没有有效输入就报告一次超时，下一帧重新建立参考。阈值针对样例选取，换车速或帧率时要重估。只看自己现有的位姿话题可用 `ros2 run leo_pose_guard pose_guard --ros-args -r pose:=/slam/camera_pose`，另开终端运行 `ros2 topic echo /status`。两端的 ROS 域和中间件要一致。

**排错**　找不到功能包时，先在当前终端重新加载 `install/setup.bash`。若停在 `discovery` 或 `pose 0`，确认按上面的命令使用 Cyclone DDS。WSL 下曾遇到默认 Fast DDS 能发现节点但收不到第一帧。

## 自动化测试

```bash
python3 -m unittest discover -s tests -v
colcon test --base-paths ros2 --packages-select leo_pose_guard --return-code-on-test-failure
colcon test-result --verbose
```

| 测试 | 检查内容 |
| --- | --- |
| [Python 样例](tests/test_poses.py) | 帧数、跳变时间和距离，空数据、重复时间戳、非法数值 |
| [C++ 单元测试](ros2/leo_pose_guard/test/test_guard.cpp) | 三维距离和边界值、时间倒退、坐标系错误、异常四元数、超时与恢复 |
| [定位切换](tests/test_localization.py) | 用合成输入测九种情况，包含运动中断流先等待、停稳后回退、连续三帧恢复 |
| [ROS 2 收发](examples/ros_demo.py) | 启动编译后的节点，逐帧对照 Python 结果，检查停发告警 |

[GitHub Actions](https://github.com/maidang0130/leo-lab-slam/actions/workflows/ci.yml) 在推送和提交 PR 时跑以上测试。实车录包的九项回放独立记录在文末。

## 系统架构

```mermaid
flowchart TB
  subgraph car["LEO · Ubuntu 16.04 / ROS 1 Kinetic"]
    L["二维激光 /scan"] --> G["Gmapping 建图"]
    G --> M["栅格图 · map_server"]
    M --> A["AMCL 定位"]
    L --> A
    A -->|map → odom_combined| N["move_base + TEB"]
    O["底盘里程计"] -->|odom_combined → base_footprint| N
    L -->|障碍观测| N
    M --> N
    T["地图目标"] --> N
    N -->|/cmd_vel| S["速度平滑"]
    S -->|/smoother_cmd_vel| B["smart_driver"]
    R["Astra Pro"]
  end
  subgraph pc["笔记本 · Ubuntu 22.04 / ROS 2 Humble"]
    R -->|RGB-D 经 SSH| V["视觉 SLAM"]
    V --> P["相机位姿、采集时间、跟踪状态"]
  end
  P -.-> H["按采集时间对齐，检查定位来源"]
  A -.-> H
  O -.-> H
  H -.-> C["候选变换或 HOLD · 旁路"]
```

激光栅格图告诉规划器哪里能走。视觉地图用来估计相机运动。要把视觉结果交给导航，还得用安装外参换到底盘坐标，再对齐地图和里程计。图中的虚线只用于对照与回放，旁路不广播导航 TF，也不会在 `HOLD` 时自动刹车。

## 我负责的部分

- **传感器接入**　把车端的 RGB 和配准深度送入 Humble，保留采集时间，做图像校正、同步及位姿与 TF 的逐帧核对。
- **导航联调**　使用厂商底盘驱动、Gmapping、AMCL 和 move_base，单独编译 TEB。保存并重载 576 × 768 的栅格图，分别跑了 0.55 m、1.20 m 空地目标和纸箱测试。
- **定位接入与排故**　实现[定位来源选择](scripts/leo_localization_gate.py)，用[录包回放](scripts/replay_leo_localization.py)检查停车切换和故障回退。对视觉跳变追到关键帧写回，另外用仿真真值核对。

## 调试记录

### 位姿延迟从 436 ms 降到 191 ms

停车时保持约 2 Hz 的输入、同一图像传输方式和视觉程序。按 RGB 采集时间关联各段日志，用 SSH 往返采样估计两台机器的钟差。下表统计从采集到订阅者收到位姿的延迟，稳定段去掉首条可关联的位姿。

| 笔记本本地通信 | 输入 / 输出 | 稳定段中位数 | P95 |
| --- | ---: | ---: | ---: |
| Cyclone DDS | 43 / 43 | 436 ms | 634 ms |
| Fast DDS 首轮 | 42 / 39 | 191 ms | 220 ms |
| Fast DDS，等订阅就绪再发图 | 48 / 48 | 191 ms | 211 ms |

第一次换到 Fast DDS 后，延迟降了，开头却少了三帧。我把发送时机改到订阅端就绪之后，下一轮收齐 48 帧。换到运动工况，目标输入 5 Hz，实测约 4.52 Hz，325 组全部输出，稳定段中位数 202 ms、P95 239 ms。后来在 WSL 还遇到过节点可见但收不到图像的情况，所以每次复测都核对实际帧数。

### 三个容易误判的现象

| 现象 | 我怎么查 |
| --- | --- |
| 跟踪状态一直正常，相机却跳了 28.7 cm | 两帧灰度和深度完全相同，171 个点估出的运动接近零。追踪到局部 BA 写回参考关键帧，具体是哪批约束引起修正仍在查。[逐帧日志](docs/local-ba-jump.md) · [新包真值对照](docs/sim-reference.md) |
| 纸箱前反复打方向 | 两次均因振荡返回 `ABORTED`。里程计在约 0.26 s 和 0.18 s 后进入持续低速。录包缺少原始速度指令，暂时不能归因到某一层。[实机记录](docs/leo-field-validation.md) |
| 车端能采图，却跑不了笔记本编译的节点 | 工控机 glibc 2.23，已有二进制依赖 GLIBC_2.34。保留车端采集和导航，笔记本运行视觉计算。[接口与分项测试](docs/interfaces.md) |

## 有实验环境时怎么复跑

[静止与运动回放](docs/replay-results.md)需另外准备 ROS 2 Humble 工作区（`robot_input_tools`、`slam_pose_diagnostics`）、视觉核心、词典、相机参数和对应录包。脚本默认从 `~/ros2_ws` 和 `~/SQA-SLAM-ROS2` 加载，可设置 `ROS_WS`、`SQA_ROOT`。全流程用到 OpenCV、NumPy 和 ROS 2 SQLite 录包插件。原始包、地图、厂商驱动、标定与研究实现均不随仓库分发。

```bash
bash scripts/replay.sh static /path/to/rosbag2 /path/to/AstraPro_rectified_slam.yaml
bash scripts/replay.sh motion
uv run --no-project --with 'rosbags==0.11.11' python scripts/summarize_nav_bag.py /path/to/navigation.bag
```

前两条各自生成运行目录。在 `summary.json` 看帧数、时间和 TF，在运动包的 `jump.json` 看最大单步对应的图像证据。静止基线曾得到 49 条位姿、49 条匹配的 TF、0 组拒绝。停播后出现 `POSE_INPUT_TIMEOUT` 符合预期，供图期间出现则先排查时间戳和订阅。

[定位切换的九项录包测试](docs/sqa-navigation-handoff.md)覆盖正常、延迟、断流、失跟、跳变、AMCL 分歧、双源不可用、会话重启和里程计中断。下一次实车先隔离速度输出，确认只有一个导航 TF 发布者，再由现场人员检查中断、取消与停车。机械臂需核实驱动、工作范围和持物反馈后单独测试。
