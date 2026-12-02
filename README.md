# auto_explore：2D 激光雷达未知环境自主探索与建图（ROS1）

slam_toolbox 建图 + move_base 导航 + 自写前沿探索节点（ROS Action 接口），
支持“探索完成/时间到 → 自动返回起点”、逐步建图过程记录和覆盖率统计。
核心算法不依赖 ROS，Windows 上就能仿真、跑对比实验；ROS 节点只是薄封装。

**在 Ubuntu 上安装和使用，看 [交接文档.md](交接文档.md)**（Ubuntu 22.04 走 Docker，20.04 原生安装）。

```
explore_ws/
├── 交接文档.md                  Ubuntu 安装 → 编译 → Gazebo → 真机 → 比赛演示，一步步操作
├── docker/                      Ubuntu 22.04 用：Noetic 镜像（Dockerfile / build.sh / run.sh）
├── setup_ubuntu.sh              Ubuntu 20.04 原生：一键装依赖 + catkin_make
├── src/auto_explore/            ROS1 包
│   ├── action/Explore.action    探索 Action（time_limit / return_home / save_map_prefix）
│   ├── src/auto_explore/        算法核心（纯 numpy/scipy，py2/py3 兼容）
│   │   ├── frontier.py          前沿检测与聚类
│   │   ├── geodesic.py          栅格最短路距离（Dijkstra）
│   │   ├── planner.py           目标点选择：nearest / greedy / utility / tour
│   │   ├── tour.py              开放 TSP（Held-Karp 精确解 / 2-opt）
│   │   ├── manager.py           状态机：EXPLORING → RETURNING → FINISHED
│   │   └── coverage.py          覆盖率、PNG 渲染、map_server 格式存图
│   ├── scripts/
│   │   ├── explore_server.py    Action 服务器（/map + TF → move_base 目标）
│   │   ├── start_explore.py     发送探索任务并打印进度
│   │   ├── coverage_logger.py   记录覆盖率 CSV、逐帧地图 PNG、机器人轨迹
│   │   └── check_setup.py       自检：雷达、里程计、TF、cmd_vel、地图
│   ├── launch/
│   │   ├── explore_slam.launch          真机：SLAM + 导航 + 探索 + 记录 + RViz
│   │   ├── sim_turtlebot3.launch        Gazebo TurtleBot3 测试
│   │   ├── robot_bringup_template.launch 真机模板：底盘 + RPLIDAR + 雷达静态 TF
│   │   ├── baseline_explore_lite.launch 对照组：explore_lite
│   │   └── explore_server.launch        只启动探索节点（配 gmapping/cartographer）
│   ├── config/                  slam_toolbox / move_base / 探索参数
│   └── test/test_core.py        单元测试（18 个）
└── tools/
    ├── sim2d/                   无 ROS 的 2D 仿真与对比实验（见 tools/sim2d/README.md）
    └── make_package.py          打包成 explore_ws_ros1.tar.gz
```

## 可参考 / 可对比的开源项目（GitHub API 核实于 2026-12-01）

| 项目 | 论文 | ROS | 传感器 | 星数 / 最近更新 | 适合本项目的程度 |
|---|---|---|---|---|---|
| [hrnr/m-explore](https://github.com/hrnr/m-explore)（explore_lite） | — | ROS1，`ros-noetic-explore-lite` 可 apt 安装 | 2D 栅格 | 432 / 2021-08 | 最常用的基线，已提供 `baseline_explore_lite.launch`；没有返回起点和限时 |
| [SeanZsya/tdle](https://github.com/SeanZsya/tdle)（`master` 分支） | TDLE, IEEE CASE 2023, [arXiv 2307.02852](https://arxiv.org/abs/2307.02852) | ROS1 Melodic/Noetic（`ROS2` 分支另有移植） | 2D 激光 | 42 / 2023-08（master） | 最贴近本题的论文复现：区域划分 + 分层规划，前沿检测来自 rrt_exploration；任何 OccupancyGrid 都能用，可直接接 slam_toolbox |
| [hasauino/rrt_exploration](https://github.com/hasauino/rrt_exploration) | Umari & Mukhopadhyay, IROS 2017 | ROS1（Kinetic，Noetic 可用社区移植 [hikashi/multi-robot-rrt-exploration-noetic](https://github.com/hikashi/multi-robot-rrt-exploration-noetic)） | 2D 栅格 | 622 / 2023-11 | 经典 RRT 前沿检测，可作为第二个基线 |
| [paulbovbel/frontier_exploration](https://github.com/paulbovbel/frontier_exploration) | — | ROS1 | 2D costmap | 298 / 2024-03 | 需要手动给探索边界多边形，适合限定场地范围 |
| [bit-lsj/HPHS](https://github.com/bit-lsj/HPHS) | HPHS, IROS 2024, [arXiv 2407.10660](https://arxiv.org/abs/2407.10660) | ROS1 Noetic，Python | 依赖 CMU 仿真框架（3D 激光、octomap） | 91 / 2025-04 | 思路可借鉴（混合前沿采样 + 子区域），移植到 2D 真机工作量大 |
| [caochao39/tare_planner](https://github.com/caochao39/tare_planner) | TARE, RSS 2021 | ROS1 Noetic | 3D 激光 | 758 / 2026-05 | 地面车 SOTA，但需要 3D 雷达和 CMU 框架，不适合 2D 雷达小车 |
| [HKUST-Aerial-Robotics/FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL) | FUEL, RA-L 2021 | ROS1 | 深度相机，无人机 | 1533 / 2024-11 | 本项目 `tour` 策略借用了它的全局 TSP 路径思想 |

建议路线：自己的 `auto_explore`（tour/utility）作为主方案，explore_lite 和 TDLE 作为真机对照组，
在同一场地、同一 slam_toolbox + move_base 配置下比较“探索完成时间、总路程、最终地图面积、是否回到起点”。


## 算法

每个规划周期（默认 1 Hz）：

1. 安全区 = 已知空闲且离障碍 ≥ `robot_radius` 的栅格；从机器人所在栅格做 Dijkstra，得到到每个栅格的路径长度。
2. 前沿 = 与未知栅格相邻的空闲栅格，按 8 连通聚类，太短的丢弃。
3. 每个前沿簇在其 `max_goal_offset` 内找一个可达的安全栅格作为候选目标（保证 move_base 能到），目标朝向前沿。
4. 候选打分，选最优，发给 move_base。目标到达/失败/卡住超时后加入黑名单。

| strategy | 打分 | 出处 |
|---|---|---|
| `nearest` | 最短路径长度 | Yamauchi 1997 经典前沿探索 |
| `greedy` | `3·欧氏距离 − 1·前沿长度`（复刻 explore_lite 的代价） | hrnr/m-explore |
| `utility` | `G·e^(−0.25·L)·e^(−0.1·|Δθ|)`，G 为从目标点射线可见的未知面积，带目标滞回 | González-Baños & Latombe 2002 |
| `tour`（默认） | 对所有候选解开放 TSP（起点为机器人，代价=路径时间+转向时间），走 TSP 的第一个点；有时间限制且 `2×TSP 时间 > 剩余时间` 时切换到 `utility` | FUEL（Zhou et al., RA-L 2021）全局路径思想的 2D 版本 |

状态机：`EXPLORING`（连续 3 次没有候选 → 探索完成）→ `RETURNING`（导航回起点，失败重试 2 次）→ `FINISHED`。
设了 `time_limit` 时，每个周期估计回家时间（已知地图上的最短路 / 实测平均速度×0.8 + 15 s 余量），
时间不够就提前返航，保证在限时内回到起点。

## 仿真对比结果（tools/sim2d，每格 3 个随机种子取平均）

无时间限制，“探索完成”= 状态机判定探索结束的时刻，“总时间”包含返回起点（arena 用 10 个种子）：

| 场景 | nearest | greedy (explore_lite 代价) | utility | tour |
|---|---|---|---|---|
| arena 8×6 m | 46 / 81 s | 43 / 76 s | **40** / **73** s | 46 / 80 s |
| office 24×14 m，12 个房间 | 587 / 613 s | 647 / 691 s | 653 / 728 s | **525** / **545** s |
| maze 14×14 m | 267 / 404 s | 302 / 407 s | 271 / 388 s | **255** / 392 s |
| hall 16×12 m，杂物 | 166 / 202 s | 182 / 233 s | 171 / 205 s | **140** / **179** s |

所有方法最终覆盖率 ≥ 99.8%，每次都回到了起点（误差 ≈ 0.2 m），0 碰撞。
tour 在多房间/杂乱场景完成得最快，原因是它先把附近的小角落扫完再离开，后期不用折返；
代价是前期覆盖率涨得慢一些（office 达到 95% 覆盖要 453 s，nearest 387 s）。
在 8×6 m 的开阔小场地，utility 比 tour 快约 6 s（40 vs 46 s，10 个种子）：场地小时路过就能扫到角落，
按信息增益走更划算。比赛场地如果是一个开阔小场地，用 `strategy:=utility`；有隔断、多房间、杂物多，用 `tour`。

有时间限制（必须在限时内回到起点）时的最终覆盖率：

| 场景 / 限时 | utility | tour（budget_factor=2，默认） |
|---|---|---|
| office 150 / 300 / 450 s | 0.50 / 0.84 / 0.95 | 0.46 / 0.85 / 0.92 |
| hall 150 / 300 s | 0.97 / 1.00 | 0.97 / 1.00（总用时 219 s vs 233 s） |
| maze 150 / 300 / 450 s | 0.36 / 0.71 / 0.99 | 0.36 / 0.65 / 0.99 |

限时紧张时 utility 略好（office 150 s、maze 300 s 差 4–6 个百分点）。如果比赛限时明显短于“探索完整个场地”
所需时间，用 `strategy:=utility`；场地能在限时内探完，用默认 `tour`。

仿真的局限：定位完美、无 SLAM 漂移、局部规划器是理想跟踪。这些结果只用于比较策略，真机时间会更长。

## 在 Ubuntu 上使用

完整步骤见 [交接文档.md](交接文档.md)。简要版：

```bash
tar xzf explore_ws_ros1.tar.gz && cd explore_ws
# Ubuntu 22.04：
bash docker/build.sh && bash docker/run.sh      # 进入 Noetic 容器
# Ubuntu 20.04：
bash setup_ubuntu.sh
# 然后（容器内或 20.04 上）：
catkin_make && source devel/setup.bash
python3 -m pytest src/auto_explore/test          # 18 个单元测试
```

### 1. Gazebo 先跑通（Noetic）

```bash
export TURTLEBOT3_MODEL=burger
roslaunch auto_explore sim_turtlebot3.launch world:=house autostart:=true
# 或手动开始：rosrun auto_explore start_explore.py _time_limit:=600 _return_home:=true _save_map_prefix:=~/maps/house
```

### 2. 真机

先启动你的底盘驱动和雷达（需要 `/scan`、`/odom`、TF `odom→base_footprint→laser`），然后：

```bash
roslaunch auto_explore explore_slam.launch max_laser_range:=8.0 base_frame:=base_footprint
rosrun auto_explore start_explore.py _time_limit:=300 _return_home:=true _save_map_prefix:=~/maps/final
```

也可以直接调用 Action：`/explore_server/explore`（类型 `auto_explore/ExploreAction`），
反馈里有状态、已用时间、已知面积、当前目标；结果里有是否回到起点、总路程、用时、地图文件。

### 3. 验收演示素材

`coverage_logger` 默认写到 `~/explore_logs/<时间>/`：
- `frames/map_0001.png …`：每 2 s 一帧地图（含轨迹、起点），做“逐步建图过程”视频：
  `ffmpeg -framerate 5 -i frames/map_%04d.png -pix_fmt yuv420p mapping.mp4`
- `coverage.csv`：时间、已知面积、空闲面积、行驶距离、位置；`coverage.png`：面积随时间曲线
- 设置 `_reference_area:=<场地可通行面积 m²>` 后 CSV 里多一列覆盖率百分比
- 结束时 `save_map_prefix` 处保存 `final.pgm/.yaml`（map_server 可直接加载）和 `final.png`

RViz（`rviz/explore.rviz`）显示：地图、雷达、代价地图、前沿点（橙）、候选目标（绿）、TSP 访问顺序（蓝线）、
当前目标（红箭头）、起点（紫）、机器人轨迹。

### 4. 真机调参清单

| 参数 | 位置 | 说明 |
|---|---|---|
| `robot_radius` / `footprint` | config/nav/costmap_common.yaml | 量实车尺寸 |
| `robot_radius` | config/explore.yaml | 比代价地图半径大 5 cm 以上，否则目标点落在膨胀区 |
| `max_vel_x`、`max_vel_theta`、加速度 | config/nav/dwa_local_planner.yaml | 按底盘能力 |
| `nominal_speed` | config/explore.yaml | 设成实测平均速度，TSP 时间估计才准 |
| `max_laser_range` | launch 参数 | 雷达有效量程（RPLIDAR A1 约 8–12 m，LDS-01 3.5 m） |
| `gain_radius` | config/explore.yaml | ≤ 雷达量程 |
| `map_update_interval` | config/slam_toolbox_async.yaml | 默认改为 1 s，前沿需要新地图 |
| `progress_timeout` | config/explore.yaml | 25 s 没移动 0.15 m 就放弃当前目标 |

常见问题：
- 一直 “waiting for map/TF”：检查 `rostopic echo /map -n1` 和 `rosrun tf tf_echo map base_footprint`。
- 目标反复失败：通常是 `robot_radius` 比代价地图小，或雷达把车体自身扫成障碍（调雷达 `range_min`/角度过滤）。
- 地图重影：降低最大速度和角速度，检查里程计精度和雷达安装 TF（base→laser）；SLAM 质量决定探索质量。

## 在 Windows 上继续调算法

```bash
cd tools/sim2d
python demo.py --world office --strategy tour     # 生成建图过程 GIF
python benchmark.py --seeds 3                     # 全部策略对比
python deadline.py --limits 150,300               # 限时 + 返回起点
python ros_stub_test.py office 200                # 用桩模块跑真实的 ROS 节点代码
python ../make_package.py                         # 打包
```
