# 规则驱动 + 轻量化联合自适应的 DWA 局部规划器（ROS 2 Jazzy / Nav2）

本仓库是课程学术论文的完整实现，对应论文第 1～3 章：

* **问题**：固定预测时域 `T` 造成场景失配；纯静态距离评价造成动态避障滞后；固定避障权重造成效率/安全失衡；前沿方法（D3DWA、VAR-MPC/IIC）在轻量平台上部署门槛过高。
* **方法**：用**前方空闲率 `F_t`** 与**动态接近风险 `R̃_t`** 两个可解释指标，在每个控制周期联合调整 **预测时域 `T_t`** 与 **避障权重 `w_obs(t)`**；不训练任何网络，也不在线求解优化问题。
* **实现**：`nav2_core::Controller` 插件，完全非侵入式地挂到 Nav2（保留全局规划器、Costmap2D、行为树）。

```
T_min = max(T_min^param, v_max / a_max + Δt_ctrl)          # 制动安全下界
T_t   = clip(T0 + k1·F_t - k2·R̃_t, T_min, T_max)           # 空间-风险联合时域
w_obs(t) = w0 + k3·R̃_t                                      # 风险驱动避障权重
F_t   = N_free / N_total                                    # 前方空闲率
R̃_t   = clip( (a/(d_t+ε) + b·max(0,-ḋ_t)) / R_ref, 0, 1)    # 归一化动态风险
v_cap(t) = v_max · clip((1-R̃_t)/(1-R_gate), 0, 1)  if R̃_t > R_gate   # 安全包络
```

`R̃_t` 的三处用途：① 收放预测时域 `T_t`；② 提升避障权重 `w_obs`；③ 在极高风险（`R̃_t > R_gate`）
时线性压低允许速度直至停车——这一项让纯“距离 + 距离变化率”的指标也能为**横穿**障碍物制动
（否则机器人的避障动作只发生在共享同一评分函数的情况下，来不及规避侧向切入）。

## 0. 系统结构（论文第 3 章框图）

```
 ① 全局路径        A* / Nav2 NavfnPlanner ──► /plan ──► 局部子目标 (lookahead 1.2 m)
                                                        │
 ② 局部空间分析     /scan 180° 扇区 ──► F_t = N_free / N_total          │
                                                        │              │
 ③ 动态风险分析     /scan 最近距离 d_t + 帧间差分 ──► R̃_t ∈ [0,1]       │
                                                        │              │
 ④ 联合自适应       T_t = clip(T0 + k1F_t − k2R̃_t, T_min, T_max)        │
                    w_obs(t) = w0 + k3R̃_t                              │
                                                        │              │
 ⑤ 改进 DWA 评价    动态窗口采样 ─► 以 T_t 变时域推演 ─► 碰撞剔除 ─► 评分 ◄┘
                    G = α_p·progress + α_h·heading + β·speed + w_obs·clearance
                                                        │
 ⑥ 运动控制         (v*, ω*) ──► /cmd_vel（加速度限幅平滑）
```

自适应律的直观意义（论文表格可直接引用）：

| 当前环境 | `F_t` | `R̃_t` | 预测时域 `T_t` | 避障权重 `w_obs` |
|---|---|---|---|---|
| 开阔、无障碍 | 高 | 低 | 较长 | 较低 |
| 狭窄通道 | 低 | 中 | 较短（≥ `T_min`） | 较高 |
| 障碍物逐渐接近 | — | 高 | 适当缩短 | 明显增大 |
| 障碍物远离 | — | 回落 | 逐渐恢复 | 逐渐降低 |

---

## 1. 目录结构

```
adaptive_dwa_nav/
├── src/
│   ├── adaptive_dwa_controller/        # 核心：Nav2 局部控制器插件（C++，无外部求解器）
│   │   ├── include/adaptive_dwa_controller/
│   │   │   ├── adaptation_core.hpp     # 纯函数：扫描统计、风险估计、联合自适应律（可单测）
│   │   │   ├── local_distance_field.hpp# 局部欧氏距离场（二叉栅格 + BFS，双线性插值）
│   │   │   └── adaptive_dwa_controller.hpp
│   │   ├── src/adaptive_dwa_controller.cpp   # DWA 采样 / 变时域推演 / 评分 / 指令平滑
│   │   └── test/test_adaptation_core.cpp     # F_t、R_t、T_t、w_obs 的单元测试
│   ├── adaptive_dwa_bringup/           # 仿真与集成
│   │   ├── urdf/adaptive_dwa_bot.urdf.xacro      # 差速机器人 + 2D 激光 + Gazebo 插件
│   │   ├── config/nav2_params.yaml               # Nav2 + 插件参数（论文默认值）
│   │   ├── config/gz_bridge.yaml                 # ros_gz_bridge 话题映射
│   │   ├── config/slam_toolbox.yaml
│   │   ├── config/scenarios/*.json               # 由 generate_assets 生成的场景描述
│   │   ├── worlds/{open_hall,narrow_corridor,intersection}.sdf
│   │   ├── maps/*.{pgm,yaml}                     # 与 SDF 几何一致的占据栅格
│   │   ├── launch/simulation.launch.py           # 一键启动 Gazebo + Nav2 + 插件
│   │   ├── launch/navigation.launch.py           # 仅 Nav2 栈
│   │   ├── launch/mapping.launch.py              # SLAM Toolbox 建图
│   │   ├── rviz/nav2_adaptive_dwa.rviz
│   │   └── scripts/{clock_filter,odom_tf_broadcaster,moving_obstacle,initial_pose_publisher}.py
│   ├── adaptive_dwa_benchmark/         # 离线栅格基准（不开 Gazebo 也能出论文数据）
│   │   └── adaptive_dwa_benchmark/{scenario,planner,controller,runner,run_benchmark}.py
│   └── adaptive_dwa_eval/              # Gazebo 实验记录与绘图
│       └── adaptive_dwa_eval/{nav_experiment,plot_run}.py
├── scenarios/                          # 场景 JSON（墙体、起终点、动态障碍物、超时）
├── results/                            # 实验输出（csv / json / png / 表格）
└── tools/
    ├── generate_assets.py              # 生成 worlds / maps / scenarios（单一几何来源）
    ├── sim_ctl.sh                      # 启停仿真（进程组管理，避免 TF 残留）
    ├── make_variant_params.py          # 生成消融参数文件
    └── run_gazebo_suite.sh             # 3 场景 × 4 变体全自动实验
```

---

## 2. 依赖与构建

```bash
# 系统依赖（Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic）
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-ros-gz ros-jazzy-slam-toolbox \
                 python3-numpy python3-scipy python3-matplotlib

cd adaptive_dwa_nav
python3 tools/generate_assets.py          # 生成 SDF / PGM / JSON
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

单元测试（不依赖仿真）：

```bash
colcon test --packages-select adaptive_dwa_controller && colcon test-result --verbose
```

> 建议给实验导出独立的 DDS 域，避免同机其它仿真干扰：
> `export ROS_DOMAIN_ID=47`（`tools/sim_ctl.sh` 默认使用 47）。

---

## 3. 三种运行方式

### 3.1 离线栅格基准（最快，直接出论文表格/图）

不启动 Gazebo，用与 SDF 完全一致的场景 JSON 做闭环仿真，对比 5 种控制器变体：

```bash
ros2 run adaptive_dwa_benchmark run_benchmark \
    --scenarios scenarios --out results/benchmark
```

输出：`episodes.csv`、`summary.csv`、`summary.md`（含 LaTeX 表）、
`trajectories_<场景>.png`、`adaptation_<场景>.png`。

### 3.2 Gazebo 仿真（可视化 / 截图 / 真实栈验证）

> 三个 world 中都内置了一台 `observer_camera`（俯视 3/4 视角、5 Hz），
> 通过 `ros_gz_bridge` 转发到 `/observer/image`，可以直接录制**真实渲染画面**用于论文配图：
> `ros2 topic echo /observer/image` 或另写一个订阅节点存 PNG（传感器系统由
> `gz-sim-sensors-system` + `--headless-rendering` 提供，无需图形界面）。

> 每次实验前先 `tools/sim_ctl.sh stop`：**必须**保证上一次仿真的
> `robot_state_publisher` / `odom_tf_broadcaster` / `gz sim` 都已退出。
> 同机残留进程会同时发布 `odom→base_footprint`，导致 TF 权威冲突、AMCL 失锁。
> 若要在同一台机器上并行多套仿真，请为每一套单独设置 `ROS_DOMAIN_ID` 与 `GZ_PARTITION`。

```bash
# 开阔大厅，带 RViz
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=open_hall rviz:=true headless:=false
# 狭窄长廊（headless）
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=narrow_corridor
# 十字路口 + 横穿动态障碍物（场景 JSON 自带 obstacle 时障碍物自动开始移动）
ros2 launch adaptive_dwa_bringup simulation.launch.py world:=intersection

# 在 RViz 里用 "2D Goal Pose" 设定目标，或命令行：
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 11.0, y: 5.0}}}}"
```

RViz 中可同时看到：全局路径 `/plan`、全部采样轨迹束 `/local_trajectories`（按得分着色）、
最优推演轨迹 `/optimal_trajectory`、以及机器人上方实时文字 `T=..s w_obs=.. F=.. R=..`。

### 3.3 全自动消融实验（推荐用于论文第 4 章）

```bash
tools/run_gazebo_suite.sh                 # 3 场景 × {fixed, horizon, weight, adaptive}
tools/run_gazebo_suite.sh intersection    # 只跑指定场景
```

每个（场景, 变体）组合都会重启仿真（重置 AMCL 与里程计），记录
`results/gazebo/<variant>_<scenario>.csv|json` 与 `summary.csv`。

---

## 4. 关键参数（`config/nav2_params.yaml` → `controller_server.FollowPath`）

| 参数 | 默认 | 含义 |
|---|---|---|
| `horizon_nominal` / `horizon_min` / `horizon_max` | 2.5 / 1.0 / 4.5 s | `T0`、`T_min`、`T_max` |
| `k_free` / `k_risk` | 1.0 / 1.6 | 空闲率增益 `k1`、风险抑制增益 `k2` |
| `obstacle_weight_base` / `k_weight` | 0.35 / 1.4 | `w0`、`k3` |
| `free_space_threshold` / `scan_range_max` / `fov_deg` | 1.5 m / 3.5 m / 180° | `d_free`、雷达截断、有效视场 |
| `risk_distance_gain` / `risk_closing_gain` / `risk_reference` | 0.30 / 0.45 / 1.20 | 风险式 `a`、`b`、归一化尺度 |
| `closing_filter_alpha` / `ego_motion_compensation` | 0.5 / true | 低通滤波、自运动补偿（区分“我靠近墙”与“障碍物冲向我”） |
| `risk_gate_enabled` / `risk_gate_threshold` | true / 0.60 | 高动态风险下的速度安全包络：`R̃ > 0.6` 时按 `(1−R̃)/(1−0.6)` 线性限速，`R̃→1` 时停车 |
| `progress_weight` / `heading_weight` / `velocity_weight` | 1.0 / 1.0 / 0.35 | 评分项权重（`progress` 为推演终点到局部目标的前进量） |
| `clearance_cap` / `collision_margin` | 2.0 m / 0.02 m | 间隙评分截断、碰撞阈值 |
| `command_accel_limit` | true | 输出指令加速度限幅（硬件友好平滑） |
| `enable_horizon_adaptation` / `enable_weight_adaptation` | true / true | 运行时消融开关 |

评分函数（在可行候选集内做 min-max 归一化，避免量纲问题）：

```
G = α_p·progress + α_h·heading + β·speed + w_obs(t)·clearance
```

`progress` 是推演终点到局部目标的前进量——**没有它，clearance 项会奖励“原地不动”**
（静止时当前间隙永远最大），这是把原始 DWA 直接搬到窄通道时会卡死的典型原因。

---

## 5. 实验设计（三场景 × 三对照 × 四指标）

**三个场景**（`scenarios/*.json` → 同时生成 Gazebo 世界与占据栅格）：

| 场景 | 文件 | 目的 |
|---|---|---|
| A 开阔区域（12×10 m，6 根柱子距起终点连线 ≥1.8 m） | `open_hall` | 检验时域放宽是否影响通行效率 |
| B 狭窄通道（1.2 m 宽、11.6 m 长、交替凸出） | `narrow_corridor` | 检验时域收缩能否避免可行速度空间崩塌 |
| C 十字路口 + 横穿动态障碍物（0.6 m/s，垂直于机器人路径） | `intersection` | 检验动态风险项与权重自适应能否改善避障 |

**三个对照**（同一份代码，只改两个开关）：

| 变体 | 预测时域 | 避障权重 | 说明 |
|---|---|---|---|
| `baseline` | 固定 2.5 s | 固定 0.35 | 传统 DWA（对应 Nav2 DWB 的等价基线） |
| `adaptive_weight` | 固定 2.5 s | 自适应 | 只做动态风险驱动的权重调整 |
| `proposed` | 自适应 | 自适应 | 本文方法 |
| `adaptive_horizon` | 自适应 | 固定 | 消融补充：证明“联合”优于“只调时域” |
| `baseline_long` | 固定 4.5 s | 固定 | 参考上界：证明时域“越长越好”不成立 |

**四个主指标**：路径长度、到达时间、最小障碍物距离、导航成功率；
**次指标**：`|a|`、`|jerk|`、`T_t` 与 `w_obs` 的均值/区间、单周期计算耗时。
场景 C 用不同障碍物相位重复 3 次（`--seeds 3`），报告 mean ± std。

两种切换方式：

1. **参数文件**（进程级，`tools/make_variant_params.py`）——用于全自动跑实验；
2. **在线服务**（不重启 Nav2，适合演示）：

```bash
ros2 service call /controller_server/enable_horizon_adaptation std_srvs/srv/SetBool "{data: false}"
ros2 service call /controller_server/enable_weight_adaptation  std_srvs/srv/SetBool "{data: false}"
```

---

## 6. 评价指标

`nav_experiment` 与 `run_benchmark` 记录同一组指标，直接对应论文表格：

| 指标 | 说明 |
|---|---|
| success | 是否在超时前到达目标（Nav2 结果为 SUCCEEDED） |
| time / duration | 导航耗时 [s] |
| path length (TL) | 实际轨迹长度 [m] |
| path efficiency | 直线距离 / 轨迹长度 |
| min clearance | 全程激光最小距离 [m]（碰撞判据 `< 0.22 m`） |
| mean \|a\|, mean \|jerk\| | 平滑性（由指令/速度序列差分） |
| T_min / T_mean / T_max, w_mean / w_max | 自适应律的工作区间与均值 |
| latency mean / p95 | 单周期计算耗时（插件内部计时） |

Gazebo 侧还会桥接 `/ground_truth/<world>`（`gz.msgs.Pose_V`），把真值位姿与滤波位姿一起画出来。

---

## 7. 工程要点（踩坑记录，可直接写进论文“实现细节”）

1. **Gazebo 时钟抖动**：`gz sim` 的 `/clock` 在 300～1000 Hz 且经桥接后约 15% 的样本乱序回退 1 ms；
   tf2 的 `Buffer` 只要检测到时钟回退就会 `clear()`，导致 `map→odom` 反复丢失、Nav2 随机失败。
   本实现用 `scripts/clock_filter.py` 重新发布 50 Hz 单调 `/clock`，所有节点通过 remap 使用它。
2. **TF 权威冲突**：`robot_state_publisher` 订阅 1 kHz 的 `/joint_states` 会把关节 TF 刷到 ~1.4 kHz；
   这里关闭了 JointState 桥接（轮子只做静态 TF），并用 `odom_tf_broadcaster` 唯一拥有
   `odom→base_footprint`，避免两个权威写同一变换导致 `TF_OLD_DATA`。
3. **残留进程**：上一次实验的 `robot_state_publisher`/`odom_tf_broadcaster` 未退出会污染下一次实验，
   `tools/sim_ctl.sh` 用独立进程组 + 进程组 `kill` 解决。
4. **复用几何**：`tools/generate_assets.py` 是 SDF、占据栅格与基准 JSON 的**唯一几何来源**，
   保证仿真、离线基准、地图三者严格一致。
5. **变时域会“惩罚自己”**（最隐蔽的一个坑）：如果局部目标的前瞻距离固定为 1.2 m，而推演时域 `T_t` 增大，
   推演终点会越过局部目标，`progress` 评价反而下降 → 机器人自动降速到 `lookahead / T_t ≈ 0.36 m/s`。
   实测开阔区比基线慢 20%。修法：`lookahead = max(lookahead_min, v_max·T_t)`，修好后开阔区与基线打平（30.5 s vs 30.4 s）。
   同理，`clearance` 评价只在**前 1.5 m 弧长**内统计（`clearance_horizon`），避免“时域越长、间隙评分越低”的系统性偏差。
6. **帧一致性**：Nav2 交给控制器的是 **map 系**全局路径，而 `computeVelocityCommands` 收到的位姿在 **odom 系**。
   直接用两者做角度差会带上 `map→odom` 的旋转偏置，机器人会原地打转（本项目实测会一路画圈撞墙）。
   必须在 `updateLocalGoal()` 中先把位姿变换到路径所在坐标系、再把局部目标变回 costmap 系。
7. **终点朝向**：本插件没有专门的原地转向行为，若 `yaw_goal_tolerance` 很小，机器人会在终点附近反复微调直至超时。
   评测路径跟踪时可把 `yaw_goal_tolerance` 放宽（本项目设为 3.15 rad）。

---

## 8. 与两篇参考工作的关系

* **D3DWA**（ArXiv 2609.22276）：同样只把 DWA 的“权重 + 预测时域”当作自适应对象、保留底层 DWA 推演与碰撞检测；
  差别在于本工作用解析规则（`F_t`、`R̃_t`）替代 D3QN，因此不需要 100 个离散动作的训练、也无需场景再训练，
  更容易在课程平台/嵌入式平台复现；同时补上了 D3DWA 未报告的平滑性（加速度/jerk）与最小间隙指标。
* **IIC / VAR-MPC**（LEM-RPTU）：本仓库借鉴了它“`nav2_core::Controller` 插件 + 独立参数处理器 + 可视化话题 +
  加速度积分平滑”的工程范式（`enable_stamped_cmd_vel` 兼容、`optimal_trajectory` 可视化、
  `command_accel_limit` 指令平滑），但不引入 CasADi 与在线最优化求解，单周期开销为毫秒级。

---

## 9. 已知限制

* 动态障碍物只做“距离变化率”级别的趋势感知，不做多目标跟踪/轨迹预测。场景 C 中障碍物与机器人
  “同时抵达”交汇点的相位下（中心距 0.49 m）任何反应式方法都无法规避，需要预测能力。
* 速度安全包络（`risk_gate`）经实测**有害**：在横穿场景里“减速让行”会让机器人停在冲突区内，
  成功率从 5/5 掉到 3/5，因此默认关闭（`risk_gate_enabled: false`），保留为消融开关。
  这本身是一个可写进论文的负面发现：**遇到横穿障碍物应当“减速并绕过”，而不是“减速并等待”**。
* 窄通道里 `T_t` 收缩到 2.0 s 使机器人对凸出墙体反应稍晚，最小间隙 0.38 m 略低于基线的 0.41 m
  （已通过 `clearance_min_span` 去掉评价项噪声放大的问题，之前会退化到 0.23 m）。
* 变时域会让 clearance 评价在不同推演长度上比较，开阔区因此比固定短时域略慢（+8.7%）；
  若追求绝对效率，可在 `T` 放宽时对 clearance 项做长度归一化。
* AMCL 定位在 12 m 场景足够，但没有做回环/多传感器融合。
* 栅格基准用 A* 提供全局路径，与 NavFn 的路径形状略有差异，结论按“同路径同参数”比较仍然公平。

---

## 10. 实验结果

### 10.1 Gazebo 全栈实测（**论文主表**，`results/gazebo/`）

Nav2 + AMCL + Costmap2D + 自定义插件；A/B 每格 3 次重复，C 用 5 个障碍物相位（目标延迟 0/3/6/9/12 s），
表内为 mean ± std（`results/gazebo/table.md` 为自动生成的版本）。

| 控制器 | A 开阔区：时间 / 最小间隙 | B 窄通道 | C 横穿 |
|---|---|---|---|
| `baseline` | 100%，30.6 ± 0.4 s / 0.70 m | 100%，24.9 ± 0.3 s / 0.41 m | **80%**，27.0 ± 3.0 s / 0.42 ± 0.14 m |
| `adaptive_horizon` | 100%，30.4 ± 0.4 / 0.76 ± 0.08 | 100%，23.8 ± 0.2 / 0.39 | 100%，25.7 ± 3.0 / 0.41 ± 0.11 |
| `adaptive_weight` | 100%，**29.9 ± 0.3** / 0.74 ± 0.06 | 100%，24.9 ± 0.1 / 0.40 | 100%，25.6 ± 0.8 / 0.42 ± 0.12 |
| **`proposed`** | 100%，30.5 ± 0.7 / 0.73 ± 0.05 | 100%，**23.4 ± 0.2** / 0.38 ± 0.01 | **100%，23.9 ± 0.3 / 0.55 ± 0.05** |

结论：

1. **开阔区无代价**：四者 29.9～30.6 s，差异与标准差同量级；`T_t` 自动放宽到 ≈3.2 s 也不拖慢通行。
2. **窄通道**：`T_t` 由空闲率主导收缩到 1.8～2.0 s，本文 23.4 ± 0.2 s 最快（比基线快 6.0%），
   代价是最小间隙少 3 cm（0.38 vs 0.41）。
3. **横穿场景三指标同时最优**：成功率 100%（基线 80%）、时间 23.9 ± 0.3 s（基线 27.0，−11.5%）、
   最小间隙 0.55 ± 0.05 m（基线 0.42，+31%）。`proposed_intersection.png` 中可见 `R_t` 在 t≈11 s 升到 0.7、
   `w_obs` 由 0.5 抬到 0.8 左右，机器人短暂减速后侧向偏移让行、随后迅速恢复速度。
4. 单周期 0.6～1.0 ms（p95 < 1 ms），15 Hz 控制周期占用约 1.5%。

### 10.2 离线栅格基准（快速迭代/作图用，`results/benchmark/`）

> 这是一个**简化代理模型**（理想里程计、无感知噪声、原始墙体不膨胀、无 costmap 膨胀），
> 只用于快速迭代参数和生成自适应曲线；定量结论以 10.1 的 Gazebo 数为准。

本地重跑：`ros2 run adaptive_dwa_benchmark run_benchmark --scenarios scenarios --out results/benchmark`

| 控制器 | A 开阔区 | B 窄通道 | C 横穿（10 相位） |
|---|---|---|---|
| `baseline` | 31.1 s ✅ | **0%**（5.35 m 处抖动卡死） | 80%，min 0.43 m |
| `baseline_long` | 34.8 s ✅ | **0%** | **0%** |
| `adaptive_horizon` | 31.1 s ✅ | 100%，23.5 s，0.40 m | 80%，0.30 m |
| `adaptive_weight` | 31.3 s ✅ | 100%，28.5 s，**0.10 m** | 80%，0.43 m |
| **`proposed`** | 31.4 s ✅ | 100%，23.5 s，0.45 m | 80%，0.26 m |

代理模型给出的定性趋势与 10.1 一致（开阔区无差异、固定长时域变差、窄通道必须动时域），
但在 B 的“基线是否失败”和 C 的“最小间隙排序”上与全栈不一致——原因是代理模型没有 costmap 膨胀、
没有 AMCL 误差，DWA 在 1.2 m 通道里会进入抖动（而非真机上的稳定通过）。**这两格请以 10.1 为准**。

`adaptation_<scenario>.png` 给出 `T_t`、`w_obs(t)` 随环境变化的曲线（开阔区 `T_t`≈3.2 s、
窄通道 `T_t` 收缩到 ≈2.0 s、十字路口进入前 `w_obs` 上升），可直接作为论文的机制示意图。

**四个主指标**

| 控制器 | 场景 A 开阔区：时间 / 最小间隙 | 场景 B 窄通道 | 场景 C 横穿：成功率 / 最小间隙 |
|---|---|---|---|
| `baseline`（T 固定 2.5 s，w 固定 0.35） | 31.1 s / 0.75 m ✅ | **0%（卡死）** / 0.20 m | 80% / 0.44 ± 0.15 m |
| `baseline_long`（T 固定 4.5 s） | **47.0 s** / 0.75 m（慢 51%） | **0%** / 0.40 m | **0%（起步即停滞）** |
| `adaptive_weight`（只调 w） | 31.3 s / 0.75 m ✅ | **0%（卡死）** / 0.22 m | 80% / 0.44 ± 0.15 m |
| `adaptive_horizon`（只调 T） | 33.4 s / 0.75 m ✅ | 100% / 23.5 s / 0.40 m | 80% / 0.39 ± 0.12 m |
| **`proposed`（联合自适应）** | 33.8 s / 0.75 m ✅ | **100% / 23.5 s / 0.45 m** | 80% / 0.34 ± 0.14 m |

**次指标（平滑性与自适应区间）**

| 控制器 | A: \|a\| / \|jerk\| / T̄ / w̄ | B: \|a\| / \|jerk\| / T̄ / w̄ | C: \|a\| / \|jerk\| / T̄ / w̄ |
|---|---|---|---|
| `baseline` | 0.03 / 0.3 / 2.50 / 0.35 | 0.02 / 0.3 / 2.50 / 0.35 | 0.04 / 0.3 / 2.50 / 0.35 |
| `baseline_long` | 0.12 / 2.2 / 4.50 / 0.35 | 0.01 / 0.2 / 4.50 / 0.35 | — |
| `adaptive_horizon` | 0.21 / 3.0 / 3.18 / 0.35 | 0.04 / 0.3 / 2.04 / 0.35 | 0.06 / 0.6 / 2.27 / 0.35 |
| `adaptive_weight` | 0.04 / 0.4 / 2.50 / 0.57 | 0.05 / 0.7 / 2.50 / **1.67** | 0.04 / 0.3 / 2.50 / 0.87 |
| **`proposed`** | 0.20 / 2.9 / 3.17 / 0.56 | **0.03 / 0.3 / 2.04 / 0.95** | 0.10 / 1.2 / 2.23 / 0.93 |

结论（可直接写进论文第 4 章）：

1. **时域必须“按需”而不是“越大越好”**（场景 A）：固定 4.5 s 在开阔区反而慢 51%，
   因为变长的推演让 clearance 评价被稀释、机器人趋向保守；自适应把 `T̄` 放宽到 3.17 s，
   时间仅 +8.7%，间隙与基线一致 → **“长时域提高效率”不成立，成立的是“时域要跟环境匹配”**。
2. **窄通道只有收缩时域才能救**（场景 B）：固定 2.5 s 与固定 4.5 s 都是 0%，
   “只调权重”也是 0%，只有时域可收缩才 100% 通过——这正是 `T_t` 的作用点。
3. **联合自适应把裕度再抬 12%**（场景 B）：与“只调时域”同速（23.5 s），
   但最小间隙从 0.40 m 提升到 0.45 m，`|jerk|` 同为 0.3（`adaptive_weight` 的 `w̄=1.67` 反而更抖）。
4. **横穿场景是“几何主导”的**（场景 C）：三者成功率同为 80%，失败的 2 个相位中障碍物与机器人
   几乎同时抵达交汇点（最近中心距 0.49 m ≈ 双方外廓之和），**任何反应式方法都无解**；
   本文方法在同相位下最小间隙略小（0.34 vs 0.44 m），因为安全包络选择“减速让行”而非“抢行”。
   这说明纯“帧间距离变化率”无法处理对抗性时序，需要轨迹预测——可直接写成“局限与展望”。
5. 实时性：离线基准里的 `compute ≈ 25 ms` 是 **Python 复现版** 的开销；
   C++ 插件在 Gazebo 中实测 **0.64 ms**（p95 < 1 ms），13～15 Hz 控制不失步。
