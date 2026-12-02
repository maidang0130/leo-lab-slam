# 用 Gazebo 真值验收短直行与转向

本次使用原有 Gazebo Fortress 场景，在运行目录的场景副本上给小车增加无噪声的三维 OdometryPublisher，读取仿真模型的运动。差速驱动原有的轮式里程计继续单独输出。使用同一台模拟相机和关闭增强的 SQA 工程基线。

录制 9.64 秒、98.0 MiB。其中有 482 条模型真值、97 条轮式里程计，RGB、深度、内参分别为 48、47、49 条。录制器接入和退出时各话题边界略有差异。实时位姿收到 49 条，其中 47 条可同时对上两路参考，覆盖采集时间 3.0 到 12.2 秒。重播只给接入节点送三路相机话题，由播放器产生回放时钟。两轮都从新进程启动，各输出 47 条位姿和 47 条 TF，拒绝 0 组，停止输入后均报告 POSE_INPUT_TIMEOUT。

## 怎么把三种测量放在一起

真值是 Gazebo 物理模型的位姿，轮式里程计反映车轮运动。两者都描述车体，视觉 SLAM 给出相机的位置。场景中相机装在底盘前方 0.25 m、上方 0.20 m。即使车只转向，相机也会绕底盘中心走一小段弧线。先按每帧图像的采集时间在相邻参考样本之间插值，再按安装位姿算出相机中心。依据第一帧对齐位置和轴方向，保持尺度固定，不用终点或后续帧拟合对齐。每一帧同时比较三维位置和相邻帧移动距离。

![同一时间轴上的相机真值、轮式里程计与视觉输出](gazebo-motion-reference.png)

| 观察对象与时段 | Gazebo 相机真值 | 轮式里程计换算到相机 | 视觉 SLAM | 前后两帧独立 RGB-D PnP |
| --- | ---: | ---: | ---: | ---: |
| 实时运行最大单步，8.2–8.4 秒 | 2.59 mm | 2.36 mm | 28.48 mm | 2.02 mm，118/119 个内点 |
| 离线回放最大单步，5.0–5.2 秒 | 18.89 mm | 18.89 mm | 24.82 mm | 20.11 mm，120/126 个内点 |

转向时图像中位光流为 6.85 px，PnP 估计旋转约 0.62°，画面会因为旋转而发生明显像素变化，平移仍很小。实时运行最大单步对应的两张图确有变化，与旧运动包中相邻图像完全一致的情况有区别。底盘起终点相距约 11.99 cm，相机起终点真值相距 12.22 cm，实时视觉估计 12.21 cm；这里比较的是两端之间的距离。逐帧三维位置与真值的最大差为实时 3.70 cm、回放 3.19 cm。整段最大单步未达到旧包的约 28 cm，旧包根因仍待定位。两段数据应各自保留。

## 自己复跑

WSL Ubuntu 22.04 中执行。已有短包可从第二段开始。第一段启动隔离的本机仿真实例，短直行、小转向后停止录制并退出，输出目录中保留场景、桥接配置、包和日志。

```bash
cd /mnt/d/AIbisai/leo-lab-slam
bash scripts/record_sim_reference.sh
```

下面使用本次已有的采集和第一轮回放。若重播得到新的输出目录，把 `replay` 改成脚本打印的目录即可。

```bash
cd /mnt/d/AIbisai/leo-lab-slam
capture=/home/maidang/slam_runs/gazebo_reference.eeo389
bash scripts/replay.sh reference "$capture/bag"
```

```bash
source /opt/ros/humble/setup.bash
replay=/home/maidang/slam_runs/leo_reference.TicdDE
python3 scripts/compare_sim_reference.py "$capture" "$replay"
```

`reference.json` 记录对齐后的输出数量、最大单步及同一时段的两种参考值，`live.csv` 与 `replay.csv` 保留每个采集时刻的坐标和误差。另一轮回放目录为 `/home/maidang/slam_runs/leo_reference.7AQ13e`。图中的回放曲线取自第一轮。旧包的后续诊断见[参考关键帧修正与在线输出](local-ba-jump.md)。
