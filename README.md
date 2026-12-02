# LEO 移动机器人视觉定位与任务验收

项目目标是让搭载 Astra Pro 和机械臂的 LEO 在实验室建图或加载地图，定位后导航到抓取位，识别并抓取指定目标，返回任务结果。当前可在宿舍复现以下实验。

| 实验 | 本轮结果 |
| --- | --- |
| LEO 实机静止 RGB-D 包 → ROS 2 → 视觉定位与诊断 | 50 对输入，49 组同步，0 组拒绝；订阅到 49 条位姿及逐条相符的 TF。停播后诊断超时 |
| Gazebo 运动包 → 同一 ROS 2 接口 | 两轮各收到 46 条位姿和 46 条 TF。约 0.28 m 的在线跳变可复现，已定位到局部 BA 对参考关键帧的修正。[逐帧核查](docs/local-ba-jump.md) |
| Gazebo 模型真值、轮式里程计与视觉位姿对照 | 新短包时长 9.64 秒。转向期间一次实时视觉单步为 28.48 mm，对应相机真值为 2.59 mm。[实验记录与复现命令](docs/sim-reference.md) |
| 同一 TUM 动态序列 → 基线与完整 SQA-SLAM | 两轮均完成 827 对输入。工程基线的 ATE RMSE 为 0.58989、0.31531 m，完整方法为 0.01640、0.01649 m。增强版当前通过文件入口验证 |

本仓维护实验启动、独立订阅验收、输入追溯、两帧运动核查和同帧评测。SLAM 算法、ROS 接入节点、诊断、仿真场景及厂商驱动来自已有工程。现场实时接入、视觉重定位、导航和抓取仍待验收。

## 本机启动

从 PowerShell 进入 `wsl -d Ubuntu-22.04`，在该终端执行。每个入口自动加载本机环境，新建输出目录并打印位置，返回 0 表示该项脚本的检查通过。

```bash
cd /mnt/d/AIbisai/leo-lab-slam
bash scripts/replay.sh static
bash scripts/replay.sh motion
bash scripts/compare_tum.sh
```

- **静止回放**从 `~/ros2_ws/bags/leo_rgbd_static_bgBZsE/rosbag2` 读取校正后的三路消息，采用包旁的 `AstraPro_rectified_slam.yaml`。节点使用米制深度和校正内参；默认域 78，Cyclone DDS 仅用本机回环。播放时不需要启动 Gazebo 或连接 LEO。
- **运动回放**读取 `~/ros2_ws/bags/gazebo_rgbd_motion_20261125_022637` 和研究工程的 Gazebo 相机配置。脚本先验消息与 TF，再在最大单步处从原包做光流和 PnP 核查。退出码和 `summary.json` 的 `interface_pass` 表示接口验收；运动证据见 `jump.json`。在线 Gazebo Fortress 的场景、桥接和启动入口位于原工作区 `simulation/gazebo_slam_diagnostics.launch.py`。
- **算法对照**默认读本机缓存 `~/.cache/leo-lab/rgbd_dataset_freiburg3_walking_xyz`。本轮从 WSL 20.04 的同名 TUM 序列复制而来。已有数据可用 `bash scripts/compare_tum.sh /实际路径/rgbd_dataset_freiburg3_walking_xyz` 指定。根目录需有 `rgb/`、`depth/`、`groundtruth.txt`。逐帧关联和掩码从研究工程的 `inputs/fr3_walking_xyz/` 读取。

## 运行依赖与输出

本机复用 Ubuntu 22.04、ROS 2 Humble、rosbag2 SQLite、Cyclone DDS、OpenCV、NumPy 和已编译的 C++ 节点。研究工程默认在 `~/SQA-SLAM-ROS2`，包含环境脚本、共享库、DBoW2、g2o、Pangolin 配置、ORB 词典、相机和两套参数。ROS 工作区默认在 `~/ros2_ws`，需有 `install/setup.bash` 和两个已安装的包。迁移时可指定 `SQA_ROOT` 与 `ROS_WS`；外部环境脚本及既有节点构建配置中也有本机绝对路径，需要一并核对。

每次运行的日志、轨迹、逐帧观测和输入哈希都在 WSL 的 `~/slam_runs/`。静止和运动回放输出 `summary.json`，算法对照输出 `comparison.json`。可在对应运行目录执行 `sha256sum -c setup.sha256` 检查输入配置与二进制是否变化。各轮目录名、指标口径及验收情况见 [回放结果](docs/replay-results.md) 和 [算法对照](docs/algorithm-results.md)。

## 排故

| 现象 | 先检查 |
| --- | --- |
| 找不到可执行文件或共享库 | source 研究工程的 environment.bash 和工作区的 install/setup.bash。用 `ros2 pkg prefix robot_input_tools`、`ros2 pkg prefix slam_pose_diagnostics` 核对 overlay，再用 ldd 看 rgbd_slam_node 实际加载的库 |
| 等待三路输入或 observer 超时 | 查本次输出的 slam.log、observer.log、diagnostics.log、playback.log。核对包元数据、播放话题、QoS、回环网络与域。用独占的 `LEO_REPLAY_DOMAIN=79 bash scripts/replay.sh static` 可排除同域其他发布者 |
| 有同步但拒绝增加 | 查彩色编码、32FC1 米制深度、frame、校正内参及 30 ms 组内时间差；核对 bag 与相机 YAML 哈希 |
| 正常跟踪时位置跳变 | 从 observed.json 取在线位姿与采集时间，回查同一时间段的原图、深度和参考运动。关机后保存的优化轨迹另行检查 |
| 给 ROS 节点传 full 参数后退出 | 当前 rgbd_slam_node 启动时检查论文模块必须关闭。复跑完整方法用 compare_tum.sh。下一步增强 ROS 接入需要提供与彩色网格和采集时间对应的语义输入，再独立验收 |
| 两组 TUM 结果差异异常 | 核对 setup.sha256、frames.sha256、slam.log 的实际开关与掩码目录、输出位姿数、共同时刻数、参考关联数。基线由同一研究库关闭增强构成 |

底盘、机械臂、地图职责、人员到场条件、分项验收和 GitHub 发布范围见 [系统接口与现场验收](docs/interfaces.md)。
