# LEO 静止与 Gazebo 运动回放验收

WSL Ubuntu 22.04.5，ROS 2 Humble，OpenCV 4.5.4。回放速率 1×，记录原始采集时间，诊断接收超时 3 s、位姿年龄上限 5 s。两类数据均调用本机 SQA-SLAM 的 `libORB_SLAM3.so`，显式加载 `slam_params_baseline.yaml`。仅发布视觉世界到相机的动态 TF。

| 新运行（位于 WSL 的 `~/slam_runs/`） | RGB / 深度 / 内参 | 同步 / 拒绝 / 调用核心 | 订阅到的位姿 / TF | 输出 Hz | TrackRGBD 均值 / 最大 ms |
| --- | --- | --- | --- | --- | --- |
| `leo_static.VN0WlF`，Astra Pro 静止 | 50 / 50 / 50 | 49 / 0 / 49 | 49 / 49 | 5.00 | 10.89 / 13.28 |
| `leo_motion.srKwou`，Gazebo 运动 | 46 / 46 / 47 | 46 / 0 / 46 | 46 / 46 | 5.00 | 9.31 / 14.59 |
| `leo_motion.pE1ih7`，同包复跑 | 46 / 46 / 47 | 46 / 0 / 46 | 46 / 46 | 5.00 | 9.21 / 13.59 |

验收程序独立订阅位姿、TF、跟踪状态和诊断，把位姿时间戳与输入包的 RGB 采集时间对齐，再逐样本核对 TF 的父子坐标、平移和四元数。三次都观测到 `WAITING_FOR_STATE → POSE_OK → POSE_INPUT_TIMEOUT`，保存的相机轨迹行数与在线位姿数一致。表中计时只覆盖核心调用。

**静止包通过输入与诊断验收。** 末帧没有输出，前 49 个 RGB 采集时间戳全部匹配，复现了之前的边界现象。最大相对首帧位移 3.91 mm，最大相邻步长 4.37 mm。静止回放缺少实机运动信息。

## 2026 年 12 月 5 日新终端复跑

在 WSL Ubuntu 22.04 用 `bash --noprofile --norc scripts/replay.sh static` 运行。脚本退出码为 0，结果保存在 WSL 的 `~/slam_runs/leo_static.dl9pqI/summary.json`。同一份实机录包的 RGB、深度和内参各 50 条，同步 49 组，拒绝 0 组。独立订阅器收到 49 条位姿及逐条匹配的 TF，输出约 5 Hz。停播后诊断进入 `POSE_INPUT_TIMEOUT`。录包、相机配置、基线配置和核心库的哈希与下表一致。

启动脚本从录包读取图像和内参，并带 `/clock` 回放。同步节点根据消息时间配组，再交给笔记本上的 SLAM 核心。验收器独立订阅位姿与 TF，检查两者在同一采集时刻是否一致。这个用例复查静态数据接口、定位输出和停播诊断。实车运动与定位精度使用另行采集的参考数据验收。

| 换机复现要带齐的内容 | 当前入口 |
| --- | --- |
| 静止样例和对应相机 YAML | 脚本从 `ROS_WS` 下的 `bags/leo_rgbd_static_bgBZsE` 找固定路径的样例。验证包约 103 MiB，另有配套的 `AstraPro_rectified_slam.yaml` |
| SLAM 配置、词典和动态库 | `SQA_ROOT` 提供基线配置、ORB 词典和核心库。其 `environment.bash` 内还引用本机 ROS 工作区、Pangolin、DBoW2 和 g2o 路径 |
| ROS 2 节点和 DDS 配置 | `ROS_WS/install/setup.bash` 提供 `robot_input_tools` 和 `slam_pose_diagnostics`。环境脚本里的 Cyclone DDS XML 路径和接入包构建配置仍引用本机目录 |

**交互终端回归。** `leo_static.P6MQvS` 停在 `Output:`。SLAM 已启动并等待图像，`playback.log` 为空。进程检查发现带超时的 `ros2 bag play` 仍连接终端输入，播放进程处于挂起状态。改为从 `/dev/null` 读取输入并禁用播放快捷键后，在交互式终端环境复跑 `leo_static.hiJnHM`，再次收到 49 条位姿和 49 条相符的 TF，脚本退出码为 0。

**显式输入回归。** 默认调用 `leo_static.cZTQnH` 和复制样例后用含空格的相对路径调用 `leo_static.sr6tTK` 均通过。两轮输出 49 条位姿和 49 条匹配的 TF。缺录包、缺相机 YAML 和只传一个路径分别返回 2，并在启动 ROS 节点前报告原因。异机验收还需解决外部工程依赖和样例获取方式。

## 仿真运动回放

**仿真运动的接口验收通过，轨迹连续性验收未通过。** 首轮最大单步是 14.0–14.2 s 的 0.2870 m，第二轮是 14.2–14.4 s 的 0.2806 m。跟踪状态两轮始终为 2。每轮均从其自身最大单步的两个时间戳回查输入包，灰度图和米制深度图分别逐像素相同。用前帧深度将角点反投影，再用两帧间的 LK 光流和 PnP RANSAC 独立估计相对运动。两次均有 171/171 个内点，中位光流 0 px，平移约 1.4×10⁻⁷ m。该图像对支持近零相对运动。现有短包只包含三路相机数据，无法由它确定物理真值或算法内部触发点。

复查时用每次 `summary.json` 的 `max_step_stamps_ns`，跳变的确切帧会变化。后续已完成[新短包的模型真值对照](sim-reference.md)与[旧包的逐帧核心追踪](local-ba-jump.md)。

| 核验对象 | SHA-256 前 12 位 |
| --- | --- |
| LEO 静止 db3 / Gazebo 运动 db3 | c9c8b2beb49a / 0381c7dfc779 |
| 校正 Astra 相机配置 / Gazebo 相机配置 | d5fa2e520472 / 801fd632652c |
| 基线配置 / 核心库 | 3e04815682bb / 16829acaa7fc |

完整摘要和文件名在每轮 `setup.sha256`。原始输入、二进制、日志和逐帧观测均保存在本机仓库外。

验收器也做过一次反例检查。在临时副本中把第 13 条 TF 的 x 分量增加 0.01 m，保持消息数和时间戳相同，检查返回非零，`tf_equals_pose_at_every_stamp` 和 `interface_pass` 均为 false。
