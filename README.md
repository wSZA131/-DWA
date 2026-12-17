# 基于动态风险感知的联合自适应 DWA 局部路径规划方法

面向 ROS 2 Nav2 的轻量级局部规划器课程项目。以 `nav2_core::Controller` 插件形式实现，
由前向激光雷达的**局部空间空闲率** \(F_t\) 与经自运动补偿、低通滤波的**动态接近风险** \(\tilde R_t\)，
在每个控制周期协同调节 DWA 的预测时域 \(T_t\) 与避障权重 \(w_{\mathrm{obs}}\)，
在保留 DWA 速度采样与碰撞检测骨架的前提下，兼顾开阔区通行效率与窄道/密集障碍区的安全性。

## 目录结构

```
.
├── README.md                  # 本文件：项目说明、环境与复现指南
├── paper/
│   ├── figures/               # 结果截图与配图（PNG + PDF）
│   │   ├── fig_arch.*         # 系统架构图
│   │   ├── fig_trajectories.* # 四类场景轨迹对比
│   │   ├── fig_compare.*      # 五方法四项指标统计对比
│   │   ├── fig_adapt.*        # 场景 C 自适应参数变化
│   │   ├── fig_scenarios.*    # 四类测试场景俯视图
│   │   └── snap_*.png         # Gazebo 运行截图
│   └── results_tables/        # 核心实验结果 CSV
│       ├── final_summary.csv  # 五方法 × 四类场景横向对比
│       └── ablation_summary.csv # 四组消融原始汇总
└── ros2_ws/                   # ROS 2 工作空间源码（可直接 colcon build）
    ├── src/
    │   ├── adaptive_dwa_controller/   # 核心 Controller 插件 + 计时代理
    │   ├── adaptive_dwa_bringup/      # Gazebo 世界、地图、launch、Nav2 参数
    │   ├── adaptive_dwa_benchmark/    # 离线栅格基准
    │   ├── adaptive_dwa_eval/         # 实验记录节点
    │   ├── tools/                     # 场景生成、实验套件、汇总脚本
    │   └── scenarios/                 # 六类场景 JSON
```

## 运行环境

| 项目 | 版本 / 配置 |
|---|---|
| 操作系统 | Ubuntu 24.04 (x86_64) |
| ROS 2 | Jazzy Jalisco |
| 仿真器 | Gazebo Harmonic |
| 导航栈 | Navigation 2（controller_server、navfn_planner、amcl、costmap_2d） |
| Python 依赖 | numpy、scipy、matplotlib |
| 控制频率 | 15 Hz |

## 依赖安装与编译

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-ros-gz ros-jazzy-slam-toolbox \
                 python3-numpy python3-scipy python3-matplotlib

cd ros2_ws
python3 src/tools/generate_assets.py        # 生成地图 / 世界 / 场景资产
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

以下所有运行命令均假设已 `cd ros2_ws` 并完成 `source install/setup.bash`。

## 运行与复现

### 单次仿真

```bash
# 开阔大厅（带 RViz）
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=open_hall rviz:=true

# 十字路口（动态横穿障碍）
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=intersection

# 发送导航目标
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 11.0, y: 5.0}}}}"
```

RViz 中可查看全局路径 `/plan`、采样轨迹束 `/local_trajectories`（按得分着色）、
最优推演轨迹 `/optimal_trajectory` 及 \(T_t,w_{\rm obs},F_t,\tilde R_t\) 状态文字。

### 复现实验表格

```bash
# 消融实验：四场景 × 四变体
tools/run_gazebo_suite.sh --repeats 3 --phases "0 6 12" \
  open_hall narrow_corridor intersection dense_obstacles

# 横向对比：五种方法（含 DWB / MPPI / RA-DWA），统一计时口径
tools/run_external_suite.sh --variants "dwa dwb mppi ra_dwa proposed" \
  --repeats 3 --phases "0 6 12" open_hall narrow_corridor intersection dense_obstacles

# 汇总
python3 tools/summarise_compare.py --csv results/external/summary.csv
```

每回合重启完整仿真栈以重置 AMCL 与里程计，结果写入 `results/` 下的 CSV/JSON。

## 关键参数（与论文表一致）

| 参数 | 值 |
|---|---|
| 机器人半径 / 碰撞判定 | 0.22 m / 0.22 m |
| \(v_{\max}, \omega_{\max}\) | 0.45 m/s, 1.60 rad/s |
| \(a_v, a_\omega\) | 1.20 m/s², 3.00 rad/s² |
| 动态窗口采样 | \(15 \times 31\) |
| \([T_{\min}, T_{\max}]\), \(T_0\) | [1.0, 4.5] s, 1.5 s |
| \((k_1,k_2)\), \(w_0\), \(k_3\) | (2.0, 1.6), 0.35, 1.4 |
| \((a,b)\), \(R_{\rm ref}\), \(d_{\rm safe}\) | (0.15, 0.80), 0.90, 1.2 m |
| 低通系数 \(\gamma\) | 0.50 |

所有参数集中于 `ros2_ws/src/adaptive_dwa_bringup/config/nav2_params.yaml`，
为论文数据的唯一配置来源。

## 结果概览

| 场景 | 结果 |
|---|---|
| A 开阔 | 五方法到达时间同量级（29.1–30.0 s），本文路径最短（12.34 m）、间隙最大（0.81 m） |
| B 窄道 | 本文最快（23.5 ± 0.2 s），验证时域自适应对窄道卡顿的缓解 |
| C 动态横穿 | RA-DWA 100%、本文 78%，为本文短板，论文已作机理分析 |
| D 密集障碍 | 本文与 MPPI 均 100% 零碰撞，本文 39.5 s，单周期 0.46 ms（DWB 的 12%、MPPI 的 16%） |

完整数值见 `paper/results_tables/`。

## 已知限制

- 动态障碍物仅采用帧间距离变化率级别的趋势感知，不做多目标跟踪或轨迹预测；
  场景 C 的高速交会相位是反应式方法的固有短板。
- 未开展实机验证；后续工作将引入时空预测并在真实差速平台上测试。
