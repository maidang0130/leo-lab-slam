# LEO 移动机器人视觉定位与任务验收

LEO 2 已完成激光建图、地图重载和 1.2 米固定路线的空地导航。车端 AMCL、move_base 和 TEB 执行导航，笔记本运行完整 SQA-SLAM，通过同一时间戳和地图坐标对照视觉位姿。纸箱实验已有振荡中止和随后停稳的记录，同一路线的绕行对照仍待完成。抓取排在移动平台验收之后。[实机验收与排故记录](docs/leo-field-validation.md)

| 实验 | 本轮结果 |
| --- | --- |
| LEO 实机静止 RGB-D 包 → ROS 2 → 视觉定位与诊断 | 50 对输入，49 组同步，0 组拒绝；订阅到 49 条位姿及逐条相符的 TF。停播后诊断超时 |
| LEO 2 静止 RGB-D 实时接入 → 笔记本 ROS 2 | 经 SSH 送入 41 组，收到 41 条位姿及逐条相符的 TF。停止输入后诊断超时。视觉增强关闭 |
| LEO 实机转向包 → 完整 SQA | 5 Hz 的 42 组图像均生成了同帧掩码。ROS 2 增强回放用这些掩码输出 42 条位姿和 TF。[部署说明与同帧对照](docs/sqa-leo-deployment.md) |
| LEO 2 停车 → 完整 SQA 即时分割 | 实时收到 46 组图像，同帧掩码、位姿与 TF 对应。跨机时钟变化伴随位姿过期告警。[停车联调实测](docs/sqa-leo-deployment.md#12-月-7-日停车实测) |
| LEO 2 在线运动 → 完整 SQA 与 AMCL 同图对照 | 主直行 18.6 cm、主转向 31.1°。134 组输入均有位姿，端到端延迟中位数 432 ms。转向后两条相对轨迹相差约 7–9 cm。[在线实测](docs/sqa-leo-deployment.md#12-月-7-日低速运动在线对照) |
| LEO 2 Fast DDS 在线复测 | 目标 5 Hz，实际约 4.52 Hz，325 组全部输出位姿。稳定段延迟中位数 202 ms，P95 为 239 ms。[优化后运动复测](docs/sqa-leo-deployment.md#12-月-7-日同源帧率对照及-fast-dds-运动复测) |
| LEO 2 固定路线空地到点 | 1.20 m 目标返回 `SUCCEEDED`，轮式里程计净位移 1.15 m，最终零速。SQA 覆盖全程，运动期间 75 条位姿。[空地基线](docs/leo-field-validation.md#12-月-7-日-12-米路线的空地基线) |
| 实机录包 → SQA 位姿接入导航的旁路验收 | 9 项定位选择用例通过，包含断流、失跟、跳变和回退。实车到点使用 AMCL，SQA 候选 TF 尚待接入 `move_base` 实车验收。[离线结果与接入步骤](docs/sqa-navigation-handoff.md) |
| Gazebo 运动包 → 同一 ROS 2 接口 | 两轮各收到 46 条位姿和 46 条 TF。约 0.28 m 的在线跳变可复现，已定位到局部 BA 对参考关键帧的修正。[逐帧核查](docs/local-ba-jump.md) |
| Gazebo 模型真值、轮式里程计与视觉位姿对照 | 新短包时长 9.64 秒。转向期间一次实时视觉单步为 28.48 mm，对应相机真值为 2.59 mm。[实验记录与复现命令](docs/sim-reference.md) |
| 同一 TUM 动态序列 → 基线与完整 SQA-SLAM | 两轮均完成 827 对输入。工程基线的 ATE RMSE 为 0.58989、0.31531 m，完整方法为 0.01640、0.01649 m。增强版当前通过文件入口验证 |

本仓维护实验启动、图像传输、输入追溯、回放验收和同帧评测。SLAM 核心、ROS 接入节点、诊断节点、仿真场景和厂商驱动作为外部依赖配置。固定场景绕行和导航采用视觉位姿前的失效回退分别验收。

## 本机启动

从 PowerShell 进入 `wsl -d Ubuntu-22.04`，在该终端执行。每个入口自动加载本机环境，新建输出目录并打印位置，返回 0 表示该项脚本的检查通过。

```bash
cd /path/to/leo-lab-slam
bash scripts/replay.sh static
bash scripts/replay.sh motion
bash scripts/compare_tum.sh
```

- **静止回放**从 `~/ros2_ws/bags/leo_rgbd_static_bgBZsE/rosbag2` 读取校正后的三路消息，采用包旁的 `AstraPro_rectified_slam.yaml`。节点使用米制深度和校正内参；默认域 78，Cyclone DDS 仅用本机回环。播放时不需要启动 Gazebo 或连接 LEO。
- **运动回放**读取 `~/ros2_ws/bags/gazebo_rgbd_motion_20261125_022637` 和研究工程的 Gazebo 相机配置。脚本先验消息与 TF，再在最大单步处从原包做光流和 PnP 核查。退出码和 `summary.json` 的 `interface_pass` 表示接口验收；运动证据见 `jump.json`。在线 Gazebo Fortress 的场景、桥接和启动入口位于原工作区 `simulation/gazebo_slam_diagnostics.launch.py`。
- **算法对照**默认读本机缓存 `~/.cache/leo-lab/rgbd_dataset_freiburg3_walking_xyz`。本轮从 WSL 20.04 的同名 TUM 序列复制而来。已有数据可用 `bash scripts/compare_tum.sh /实际路径/rgbd_dataset_freiburg3_walking_xyz` 指定。根目录需有 `rgb/`、`depth/`、`groundtruth.txt`。逐帧关联和掩码从研究工程的 `inputs/fr3_walking_xyz/` 读取。

如果把静止样例移到另一个位置，同时传入录包目录和它配套的相机 YAML：

```bash
bash scripts/replay.sh static "/样例目录/rosbag2" "/样例目录/AstraPro_rectified_slam.yaml"
```

录包目录包含 `metadata.yaml` 和一个 SQLite `.db3` 文件。该入口复验现有 LEO 静止样例，验收器按已知话题、时间戳和帧数检查。包或 YAML 缺失时，脚本在启动 ROS 节点前打印对应路径并返回 2。

如果手头有现场 ROS 1 导航包，可在安装 Python 和 uv 的电脑上离线复算中止状态、速度和里程计。命令从仓库根目录运行。

```bash
uv run --no-project --with "rosbags==0.11.11" python scripts/summarize_nav_bag.py /path/to/obstacle.bag
```

## 实机视觉定位

车端启动 Astra RGB-D 驱动，确认彩色流与配准深度流可读。在笔记本启动本地 SegFormer 服务，终端打印 READY 和监听端口。

```bash
python3 scripts/serve_sqa_masks.py --model /path/to/checkpoint --research-core /path/to/SQA-SLAM
```

在 ROS 2 Humble 终端复用已认证的 SSH 控制连接。原始 RGB 标定用于图像校正，校正后的 SQA 相机 YAML 用于跟踪。增强节点的独立编译步骤见部署说明。[SQA 部署与复现](docs/sqa-leo-deployment.md)

```bash
LEO_CAR=b LEO_RGB_CALIBRATION=/path/to/raw_rgb.yaml \
LEO_LIVE_RMW=rmw_fastrtps_cpp LEO_USE_ROBOT_CLOCK=1 \
LEO_RGBD_COMPRESS=jpeg LEO_LIVE_RATE_HZ=5 LEO_PROFILE_TIMING=1 \
bash scripts/live_sqa.sh PORT /path/to/rgbd_slam_node /path/to/rectified_camera.yaml
```

脚本打印输出目录。用 `LEO_CAR=a` 选择 1 号车。用 `python3 scripts/summarize_leo_timing.py RUN_DIR` 汇总采集到位姿的分段延迟。实机地图、录包、标定、模型权重和厂商工作区由使用者在本机提供。

现有实机包还能复验 SQA 和 AMCL 的定位来源选择，覆盖采集时间对齐、延迟、断流、位置跳变及停车后的回退。[定位接入与离线复验](docs/sqa-navigation-handoff.md)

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
| 给 ROS 节点传 full 参数后退出 | 基线 rgbd_slam_node 限制论文模块开关。按照部署说明编译支持逐帧掩码的入口，或用 compare_tum.sh 运行文件版算法对照 |
| 两组 TUM 结果差异异常 | 核对 setup.sha256、frames.sha256、slam.log 的实际开关与掩码目录、输出位姿数、共同时刻数、参考关联数。基线由同一研究库关闭增强构成 |

底盘、机械臂、地图职责、人员到场条件、分项验收和 GitHub 发布范围见 [系统接口与现场验收](docs/interfaces.md)。
