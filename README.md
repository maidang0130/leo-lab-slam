# LEO 移动机器人导航与视觉定位

我在实验室的 LEO 上做了两件事。先让小车在保存过的地图上走到指定位置，再检查 Astra Pro 算出的相机位姿，能不能及时、稳定地用在底盘导航上。

**实车走到了 1.20 m 的空地目标。** 从起步到 `SUCCEEDED` 用了 16.72 s，最后一条导航反馈离目标 3.79 cm，轮式里程计净位移 1.149 m，末帧线速度和角速度都为零。3.79 cm 是导航反馈与目标的差值，现场没有独立测量的真实终点误差。

这次开车用的是 **AMCL**。笔记本同时运行 [SQA-SLAM](https://github.com/maidang0130/sqa-slam-project)，运动期间收到 75 条视觉位姿，延迟中位数 212.7 ms。视觉直接参与导航、同一路线放纸箱绕行、到位抓取还要上车验证。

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
