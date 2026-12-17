# 基于动态风险感知的联合自适应 DWA 局部路径规划方法

面向 ROS 2 Nav2 的轻量级局部规划器课程项目。以 `nav2_core::Controller` 插件形式实现，
由前向激光雷达的**局部空间空闲率**与经自运动补偿、低通滤波的**动态接近风险**，
在每个控制周期协同调节 DWA 的预测时域与避障权重，在保留 DWA 速度采样与碰撞检测骨架的前提下，
兼顾开阔区通行效率与窄道/密集障碍区的安全性。

## 仓库内容

```
├── paper/                  # 论文源码（LaTeX）与配图
│   ├── main.tex
│   ├── ref.bib
│   ├── figures/            # 架构图、轨迹对比、统计对比、场景图、Gazebo 截图
│   └── results_tables/     # 核心结果数据（五基线表、消融汇总表）
├── ros2_ws/                # ROS 2 工作空间源码（可直接 colcon build）
│   ├── src/
│   │   ├── adaptive_dwa_controller/   # 核心 Controller 插件 + 计时代理
│   │   ├── adaptive_dwa_bringup/      # Gazebo 世界、地图、launch、Nav2 参数
│   │   ├── adaptive_dwa_benchmark/    # 离线栅格基准
│   │   ├── adaptive_dwa_eval/         # 实验记录节点
│   │   ├── tools/                     # 场景生成、实验套件、汇总脚本
│   │   └── scenarios/                 # 六类场景 JSON
│   └── README.md           # 完整工程说明（参数表、踩坑记录）
└── 提交说明.md             # 运行环境、编译与复现指南
```

## 运行环境

Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Navigation 2。

## 快速开始

```bash
cd ros2_ws
python3 src/tools/generate_assets.py       # 生成地图/世界/场景
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 单次仿真演示
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=open_hall rviz:=true

# 复现实验（详见 提交说明.md）
tools/run_external_suite.sh --variants "dwa dwb mppi ra_dwa proposed" \
  --repeats 3 --phases "0 6 12" open_hall narrow_corridor intersection dense_obstacles
```

## 核心结果

- 开阔区/窄道：五方法均可通行，本文窄道最快（23.5 s）。
- 密集障碍：本文与 MPPI 均 100% 零碰撞，本文单周期 0.46 ms（DWB 的 12%、MPPI 的 16%）。
- 动态横穿：本文 78%，低于 RA-DWA 的 100%，论文中已给出机理分析与局限讨论。

完整数据见 `paper/results_tables/`，论文表 4–7 与之一致。
