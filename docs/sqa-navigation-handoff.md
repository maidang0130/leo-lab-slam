# SQA 位姿接入 LEO 导航的离线验收

LEO 的导航坐标链为 `map → odom_combined → base_footprint`。SQA 以 `slam_world` 输出相机位姿。适配器先用安装外参把相机位姿换算为底盘位姿。在停车且有近期 AMCL 观测时，它用同一采集时刻的底盘位姿建立视觉世界到 `map` 的固定对齐。此后每条 SQA 观测均用其原始采集时间查询导航里程计，计算候选 `map → odom_combined`。控制时刻的底盘位置可由该候选变换与最新导航里程计组合得到。

## 当前接口

| 入口或话题 | 作用 |
| --- | --- |
| `scripts/leo_pose_wire.py ros2-send` | 从 Humble 读取 `/slam/camera_pose`、跟踪状态和诊断，以逐行 JSON 输出位姿、健康状态和纳秒采集时间 |
| `scripts/leo_pose_wire.py ros1-receive` | 从已认证 SSH 管道接收数据，在 Kinetic 里发布到 `/leo/sqa_navigation/input` |
| `scripts/leo_navigation_shadow.py` | 使用同一定位选择逻辑，读取底盘速度、导航里程计 TF 和 AMCL，发布候选变换及决策 |
| `/leo/sqa_navigation/map_to_odom_candidate` | 单个 `TransformStamped` 候选，头部是决策时间，测量时间在状态中记录 |
| `/leo/sqa_navigation/status` | 发布 `AMCL`、`SQA` 或 `HOLD`、选择原因、停稳判定、原始测量时间及数据年龄 |

当前适配器使用独立的候选话题。遇到 `HOLD` 时只发布状态，实车停车和导航取消需要由后续的导航接入层执行。源切换须满足连续停车 0.5 秒。过期、跳变或失跟导致当前 SQA 失效时先进入 `HOLD`。AMCL 观测还要通过时效、协方差和与前一定位源的一致性检查。SQA 恢复后需要 3 帧有效观测才能重新参与，传输进程重启后由操作者核对起点并重新建立对齐。

离线门限为视觉年龄 0.75 秒、AMCL 年龄 1.5 秒、里程计年龄 0.35 秒、一致性差异 0.18 米和 0.20 rad。3 帧、0.18 米及 0.20 rad 为第一版验收参数，需要在场地复核。轮速停车判断使用 `|linear.x| ≤ 0.01 m/s` 与 `|angular.z| ≤ 0.02 rad/s`。原始 AMCL 在停车时可能长期无新观测，验收要复用已测过的静止观测更新或等效健康机制。相机外参沿用前轮轴安装初值，实际安装变化后需重核。

## 用已有实机运动包回放

在包含 Python 和 uv 的环境运行，定位话题名按录包变更。

```bash
uv run --no-project --with 'rosbags==0.11.11' python scripts/replay_leo_localization.py \
  /path/to/telemetry.bag /path/to/observed.json /path/to/robot_clock.log \
  --amcl-topic /leo_shadow_28901/amcl_pose
```

复用 Fast DDS 运动复测的 325 条 SQA 位姿、261 条 AMCL 位姿和底盘 TF。位姿接收时间以记录的位姿年龄估计，ROS 1 TF 以录包接收顺序提供，避免在当前时刻提前使用尚未收到的 TF。故障注入从第一段直行开始之后进行。九项决策用例如下。

| 输入情形 | 验收结果 |
| --- | --- |
| 正常 | 停车完成对齐，随后直行期间选择 SQA |
| 额外延迟或丢掉 SQA 输入 | 运动期间进入等待，停车后回退 AMCL，视觉恢复后重新选择 SQA |
| 视觉失跟或注入 0.50 m 位置跳变 | 拒绝异常位姿，运动期间进入等待，停车后回退 |
| 视觉不可用且 AMCL 也不可用 | 两路都不可用期间继续等待，恢复后才重新选择 |
| 视觉不可用且 AMCL 大幅偏离最后一次输出 | 持续等待 |
| 视觉传输会话重启 | 停车后回退 AMCL，等待人工重新建立视觉对齐 |
| 底盘里程计中断 | 进入等待，恢复底盘反馈和停车确认后再选择 |

离线证据为 `acceptance.json`。它记录首次等待原因、来源切换时的停车状态和各工况的最终来源。回放使用的是原先记录的底盘运动，验收结果表示**应如何决定**，实车命令停止、停车和回退之后继续到点另行验证。

## 12 月 8 日笔记本验证

- Humble 进程间测试使用 Cyclone DDS。位姿输出保留采集时间戳 `1796674522692529571` 和原位置。测试分别验证了显式超时诊断、诊断停止更新后收到位姿时的超时判定。
- 同一段 5 Hz 实机 RGB-D 用 Cyclone DDS 复跑。79 组校正图像全部输出位姿及 TF。转发脚本输出的 79 条位姿和采集时间与独立观察者逐条相同。开头 3 条随 `WAITING_FOR_STATE` 标为不健康，另 76 条随 `POSE_OK` 输出。健康消息中出现 `POSE_TIME_INVALID`，停发后报告 `POSE_INPUT_TIMEOUT`。回放验证笔记本的数据通路，导航接入以车端采集时间和实机位姿年龄为准。
- 当天在 WSL 复现了 Fast DDS 默认本机配置下能发现节点、消息回调收不到数据的现象。实验性回环 UDP 配置通过小消息测试，同段 79 组图像回放收到 0 组。它只留在本地证据中。12 月 7 日已跑通的实机 Fast DDS 配置按原条件复核，现场优先选择启动后能实际收到图像和位姿的配置。
- 本地记录汇总在 `LEO_camera_review/leo2_sqa_navigation_replay_20261208`，其中 `real_wire_summary.json` 保存转发核对结果。Kinetic 侧的 Python 2.7 语法已检查，ROS 1 节点和 SSH 接力需车端联调。

## 下次实机的接入顺序

### 换回 1 号车

同车型、同一场地继续使用现有 `navigation.yaml` 和 `navigation.pgm`。它们保存在笔记本的 `LEO_camera_review/leo2_20261205/first_nav.0Ncvwp`，同场地的短路线保存在 `LEO_camera_review/leo2_fixed_pair_20261207/route.json`。把两份地图文件一起复制到车端试验目录，地图加载和 AMCL 初始位姿设置按现有流程执行。

沿用同一台 Astra Pro 及之前的彩色标定。停车接入时一并确认三项即可。

1. 笔记本连到 1 号车的实际热点，车端使用与工控机对应的 SSH 连接。
2. RViz 中激光扫描对得上保存的墙线，能读取当前 AMCL 位姿及 `odom_combined → base_footprint`。
3. 同时收到配准 RGB-D，搬装后的光心位置和朝向与外参初值一致到可用于短目标联调。用旁路位姿、轮式里程计和 AMCL 的对照检查坐标方向与明显跳变。

保持已验收的 5 Hz 目标输入和车端时钟。连接 1 号车时设置 `LEO_CAR=a`，实时入口的图像流和车端时钟探针都会用这一连接。先用下方命令建立 SSH 控制连接，再运行原实时入口。

离线九项故障回放、棋盘格内参和现有场地地图可沿用。现场验收集中在停车旁路接入、单一定位 TF 与停车联动、一条 SQA 短目标和一条纸箱绕行路线。若要量化两种导航模式的差异，再在同一辆车上采对照数据。

### 停车接线和检查

在笔记本 Ubuntu 22.04 的工程终端，把四个文件复制到车端新目录。若尚未建立 SSH 控制连接，登录时按提示输入车端密码。

```bash
cd /path/to/leo-lab-slam
export LEO_SSH_HOST=your-ssh-alias
export LEO_CAR=a
car=${LEO_CAR}
robot=${LEO_SSH_HOST:?Set LEO_SSH_HOST}
control=${LEO_SSH_CONTROL:-$HOME/.ssh/leo-car-$car-control}
ssh_alias="leo-lab-car-$car"
ssh -S "$control" -o "HostKeyAlias=$ssh_alias" -O check "$robot" ||
    ssh -S "$control" -o "HostKeyAlias=$ssh_alias" -MNf "$robot"
ssh_options=(-o "ControlPath=$control" -o "HostKeyAlias=$ssh_alias" -o BatchMode=yes -o ConnectTimeout=4)
ssh "${ssh_options[@]}" "$robot" 'mkdir -p "$HOME/leo_sqa_nav"'
scp "${ssh_options[@]}" scripts/leo_navigation_shadow.py scripts/leo_localization_gate.py \
    scripts/leo_pose_math.py scripts/leo_pose_wire.py "${robot}:leo_sqa_nav/"
```

2 号车对应 `LEO_CAR=b`。向 1 号车复用地图时，在同一终端继续执行。

```bash
map_source=/path/to/first_nav.0Ncvwp
ssh "${ssh_options[@]}" "$robot" 'mkdir -p "$HOME/leo_sqa_nav/map"'
scp "${ssh_options[@]}" "$map_source/navigation.yaml" "$map_source/navigation.pgm" \
    "${robot}:leo_sqa_nav/map/"
```

在车端 SSH 的**定位适配器窗口**，确认底盘 TF 和实际 AMCL 话题已就绪。默认使用 `/amcl_pose`。如果用隔离的 AMCL，按实际完整话题名替换。运行后该窗口保持开启。

```bash
source "$HOME/dashgo_ws/devel/setup.bash"
rostopic info /amcl_pose
python "$HOME/leo_sqa_nav/leo_navigation_shadow.py" _amcl_topic:=/amcl_pose
```

在笔记本 Ubuntu 22.04 的**位姿转发窗口**，沿用运行 SQA 的 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 和本机通信设置。下面使用实时入口的默认 ROS 域和 Cyclone DDS。如果实时入口用 Fast DDS，载入环境后设 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 和 `ROS_LOCALHOST_ONLY=1`。若重新开了窗口，先重新设置上方的 `robot`、`control` 和 `ssh_options`。

```bash
cd /path/to/leo-lab-slam
source "$HOME/SQA-SLAM-ROS2/environment.bash"
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${LEO_LIVE_DOMAIN:-86}
set -o pipefail
python3 scripts/leo_pose_wire.py ros2-send | ssh -T "${ssh_options[@]}" "$robot" \
    'source "$HOME/dashgo_ws/devel/setup.bash" && exec python "$HOME/leo_sqa_nav/leo_pose_wire.py" ros1-receive'
```

在另一车端 SSH **观察窗口**，先看 `source`、`reason`、`stationary` 和 `measurement_age_ms`。确认近时 AMCL 和停车证据后，选择应从 AMCL 切到 SQA。停止位姿转发，观察超时和回退。如果重启转发进程，适配器会记录 `reset_required`。核对现实位置与 AMCL 后，在车停稳时重启适配器以建立新会话的起点。

```bash
source "$HOME/dashgo_ws/devel/setup.bash"
timeout 5s rostopic echo -n 10 /leo/sqa_navigation/status
timeout 5s rostopic echo -n 1 /leo/sqa_navigation/map_to_odom_candidate
```

### 导航验收顺序

1. 在导航速度隔离的条件下，核对候选变换、停发和回退信号。沿用已成功到点的地图、AMCL 和路线作为对照。
2. 完成导航取消和停稳确认，再把 `map → odom_combined` 的发布权交给唯一的接入层。AMCL 保留备用位姿，验证它的 TF 广播已停用。保持导航输出隔离，记录 SQA 候选、实际 TF、`move_base` 输出和导航目标，核对规划器用到的底盘位姿确实来自 SQA。
3. 现场低速短路线先验证正常到点和停稳，再验证中途断流。记录导航取消、轮速归零及停稳后的 AMCL 回退。验收完成后再用同起点同目标做纸箱绕行对照。整理同一组录包和配置，作为项目复现依据。
