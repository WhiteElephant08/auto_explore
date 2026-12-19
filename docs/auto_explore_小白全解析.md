# `auto_explore` 实机自主探索建图：零基础小白全解析

> 这份文档专为**从来没学过 ROS** 的同学编写。读完之后，你不仅能听懂“小车是怎么自己画地图、自己决定往哪走、自己回家”的，还能对照着找到我们项目里**每一个文件、每一段核心逻辑、每一个参数**的作用，并明白**为什么刚才建图效果不够理想、该怎么一步步调好**。

---

## 一、先用 3 分钟搞懂“ROS 到底是什么”

可以把 **ROS（机器人操作系统）** 想象成一个**机器人内部的微信工作群**，里面有 5 个核心概念：

| ROS 术语 | 生活比喻 | 在我们这台小车里的实际例子 |
| --- | --- | --- |
| **`roscore`（Master）** | **群管理员 / 通讯录** | 跑在 **Ubuntu 20.04 笔记本**上，负责帮所有程序互相找到对方（没有它，大家连群都进不去） |
| **Node（节点）** | **群里的一个员工** | 比如：管电机的员工、管雷达的员工、画地图的员工、负责导航开车的员工、决定去哪儿的员工 |
| **Topic（话题）** | **群里的某个广播频道** | `/scan`（雷达广播自己看到了多远）、`/odom`（车轮广播自己走了多远）、`/cmd_vel`（有人喊“往前 0.1 m/s”）、`/map`（最新画好的地图） |
| **TF（坐标变换）** | **一把随时更新的尺子** | 告诉所有人：“地图原点 → 出发点 → 小车底盘 → 激光雷达装在车头哪个位置”，这样雷达扫到的点才能准确画到地图上 |
| **Action（动作）** | **带进度条的派单任务** | 比如你点“开始探索 120 秒并回家”，它执行期间会每秒汇报进度，中途你还能随时取消 |
| **Launch 文件** | **一键叫齐所有员工上班的脚本** | `.launch` 文件（XML 格式），一条命令同时启动好几个 Node 并加载它们各自的配置 |

### 两台机器怎么配合？（总架构图）

```mermaid
flowchart LR
  subgraph PI["机器人端: 树莓派 (Ubuntu 16.04 + ROS Kinetic)"]
    CORE["turtlebot3_core\n(连 OpenCR 下位机)"]
    LIDAR["turtlebot3_lds\n(连激光雷达)"]
  end

  subgraph PC["PC 端: Ubuntu 20.04 笔记本 (ROS Noetic)"]
    MASTER["roscore\n(通讯录)"]
    REMOTE["robot_state_publisher\n(发布车身到雷达TF)"]
    SLAM["slam_toolbox\n(画地图 + 修正位置)"]
    MB["move_base + DWA\n(算路线 + 避障开车)"]
    EXP["explore_server.py\n(大脑: 选下一个探索点)"]
    START["start_explore.py\n(派单按钮 + 打印进度)"]
    LOG["coverage_logger.py\n(行车记录仪 + 存曲线)"]
    RVIZ["RViz\n(3D 监控画面)"]
  end

  LIDAR -- "/scan (激光距离)" --> SLAM
  LIDAR -- "/scan" --> MB
  CORE -- "/odom + TF odom->base_footprint" --> SLAM
  CORE -- "/odom" --> MB
  CORE -- "/joint_states" --> REMOTE
  REMOTE -- "TF base_footprint->base_scan" --> SLAM
  SLAM -- "/map + TF map->odom" --> EXP
  SLAM -- "/map" --> MB
  SLAM -- "/map" --> LOG
  START -- "Action: ExploreGoal" --> EXP
  EXP -- "Action: MoveBaseGoal" --> MB
  MB -- "/cmd_vel (速度指令)" --> CORE
  EXP -. "Markers (彩点/箭头)" .-> RVIZ
  SLAM -. "/map" .-> RVIZ
```

**一句话总结整条流水线**：
1. 树莓派当**“手和眼睛”**：把雷达距离 `/scan` 和车轮里程 `/odom` 发给电脑，再听电脑发的 `/cmd_vel` 转动轮子；
2. 电脑里的 `slam_toolbox` 当**“画师”**：边收雷达和里程计边拼出一张实时地图 `/map`；
3. 电脑里的 `explore_server.py` 当**“总指挥”**：每秒看一眼地图，找出还没探过的地方，挑一个最划算的点派给司机；
4. 电脑里的 `move_base` 当**“司机”**：绕开障碍物、控制速度和转弯，把车开到总指挥指定的地方；
5. 全部探完（或时间快到了），总指挥就派司机把车开回起点，并自动保存地图。

---

## 二、整个项目的文件夹地图（所有代码一目了然）

这个仓库设计得非常干净，**把“算法大脑”和“ROS 通信外壳”完全分开了**：

```text
explore_ws/
├── src/auto_explore/
│   ├── action/
│   │   └── Explore.action                  # “探索任务”的派单格式（输入/输出/进度）
│   │
│   ├── src/auto_explore/                   # 【算法核心】纯 Python+numpy/scipy，完全不依赖 ROS
│   │   ├── grid.py                         # 地图格子数据结构与坐标换算
│   │   ├── frontier.py                     # 找“前沿”（已知和未知的交界线）并分组
│   │   ├── geodesic.py                     # 算“绕开墙的真实走路距离”（Dijkstra）
│   │   ├── tour.py                         # 规划“顺路逛完所有目标”的最短顺序（TSP）
│   │   ├── planner.py                      # 规划器：结合前沿/距离/可见未知面积选最佳目标
│   │   ├── manager.py                      # 状态机：什么时候探索、拉黑失败点、什么时候回家
│   │   └── coverage.py                     # 计算覆盖面积、渲染 PNG 图片、保存 .pgm/.yaml 地图
│   │
│   ├── scripts/                            # 【ROS 外壳节点】把上面的算法接入微信群
│   │   ├── explore_server.py               # 1Hz 主循环：收地图和位姿 -> 调 manager -> 指挥 move_base
│   │   ├── start_explore.py                # 发任务的客户端脚本（打印 [EXPLORING] 进度）
│   │   ├── coverage_logger.py              # 行车记录仪：每 2s 存一帧 PNG + CSV + 曲线图
│   │   └── check_setup.py                  # 启动前体检工具（查雷达/里程计/TF/cmd_vel/地图）
│   │
│   ├── launch/                             # 【一键启动文件】
│   │   ├── explore_turtlebot3_real.launch  # ⭐ 我们新增的实机入口（自动补齐 TF + 量程 3.5m）
│   │   ├── explore_slam.launch             # 启动 SLAM + move_base + 探索 + 记录 + RViz
│   │   ├── sim_turtlebot3.launch           # Gazebo 仿真测试入口
│   │   ├── explore_server.launch           # 只启动探索节点（配别的建图算法用）
│   │   ├── baseline_explore_lite.launch    # 对照组：换成开源 explore_lite
│   │   └── robot_bringup_template.launch   # 通用底盘+思岚雷达驱动模板（本车不用）
│   │
│   ├── config/                             # 【所有可调参数】改完重启动就行，不用重新编译
│   │   ├── explore.yaml                    # 探索策略、半径、速度估计、超时、返航余量
│   │   ├── slam_toolbox_async.yaml         # 建图参数（地图分辨率、更新频率、量程、回环检测）
│   │   └── nav/
│   │       ├── costmap_common.yaml         # 车身尺寸 footprint、雷达图层、障碍膨胀半径
│   │       ├── global_costmap.yaml         # 全局代价地图（管大局绕墙）
│   │       ├── local_costmap.yaml          # 局部代价地图（车周围 3×3m，管实时避障）
│   │       ├── move_base.yaml              # 导航大管家（全局/局部规划器选择、恢复行为）
│   │       └── dwa_local_planner.yaml      # 司机油门方向盘限制（最高速度、加速度、到点容差）
│   │
│   ├── rviz/explore.rviz                   # RViz 显示配置（预先勾好地图/雷达/橙点/箭头）
│   └── test/test_core.py                   # 18 个单元测试（验证核心算法没写错）
│
└── tools/sim2d/                            # 无 ROS 的 2D 简易仿真器（在 Windows 就能测算法）
```

---

## 三、核心算法逐文件详解（就像“蒙眼走迷宫画地图”）

想象把你蒙上眼放进一个黑屋子，手里只有一把只能测 `3.5 m` 的激光尺子。你怎么把整间屋子画完再走回门口？这 7 个文件干的就是这件事：

### 1. `grid.py` — 地图到底怎么存？（方格纸）
- 把真实地面切成一张 `5 cm × 5 cm` 的大号方格纸（`resolution = 0.05`）。
- 每个格子里只填一个整数：
  - **`-1`**：**未知**（灰色，还没照到过）
  - **`0 ~ 64`**：**空闲可走**（白色，`occupied_thresh = 65` 以下都算空地）
  - **`65 ~ 100`**：**障碍/墙**（黑色，不能撞）
- 提供两个最常用的换算函数：
  - `world_to_grid(x, y)`：真实世界米制坐标 → 第几行第几列格子；
  - `grid_to_world(gx, gy)`：格子序号 → 格子中心的真实世界坐标。
- `known_area()` 和 `free_area()`：数有多少个非 `-1` / 空闲格子，乘以每格面积（`0.05 × 0.05 = 0.0025 m²`），就是你终端里看到的 `known=6.4m^2`。

### 2. `frontier.py` — 怎么找“还没探过的地方”？（前沿 Frontier）
- **前沿的定义**：一个**白色空地格子**，它的上下左右和对角 8 个邻居里**至少有一个是灰色未知格子**。
  - 直觉：站在白格往灰格看，那里就是“能继续向外开拓的新大陆边界”！
- 代码实现很巧妙：`ndimage.binary_dilation` 先把所有灰色未知区向外胖一圈（地图边缘外也当成未知 `border_value=1`），再和白色空地取交集 `grid.free & near_unknown`，瞬间找出所有前沿点（也就是 RViz 里的**橙色点**）。
- 然后用 `ndimage.label` 把挨在一起（8 连通）的橙色点分成一簇一簇（`Frontier`），把长度太短的碎点簇丢掉（由 `min_frontier_size` 控制，比如 `< 0.30 m` 就不管，防止追着噪点跑）。

### 3. `geodesic.py` — 怎么算“真正要走多远”？（不是直线距离！）
- 隔着一堵墙，直线距离只有 `0.5 m`，但绕门走过去可能要 `5 m`。所以不能只用勾股定理！
- 里面做了两件关键事：
  1. `clearance(occupied, resolution)`：用欧氏距离变换算出**每个格子离最近墙壁有多远**（米）。
  2. `DistanceField`：只允许在“安全区”里走，把相邻可走格子连成图（横竖代价 `1`，斜着代价 `√2`），用 **Dijkstra 最短路算法**一次性算出从机器人出发到所有安全格子的真实路径长度。
- 另外 `pairwise_distances` 会把地图缩小（下采样到 `tour_resolution = 0.1 m`）再两两算所有候选点之间的距离，速度提高很多，给 TSP 排序够用了。

### 4. `tour.py` — 有好几个地方没探，按什么顺序逛最省路？（开放 TSP）
- 经典“旅行商问题（TSP）”：从当前位置出发，把每个候选点各去一次，**不用在最后一个点绕回来**，总耗时最短。
- 当候选点 **`≤ 10` 个**：用 **Held-Karp 动态规划**求出**全局绝对最优顺序**；
- 当候选点 **`> 10` 个**：用**最近邻构造 + 2-opt 局部翻转优化**求出近似最优顺序（避免计算爆炸）。
- 这借鉴了知名无人机探索论文 **FUEL（RA-L 2021）** 的思想——先把附近的小角落顺路扫光，减少后期大范围折返。

### 5. `planner.py` — 核心决策大脑（每次 1 秒钟做一次）
每执行一次 `plan()`，都会按严格 6 步走：
1. **划出安全区**：`safe = 已知空地 & (离墙距离 >= robot_radius)`。
2. **定位起点种子**：把机器人所在格子吸到 `0.6 m` 内最近的安全格 `seed`（防止车偶尔贴墙导致算不出路径；如果连 `0.6 m` 内都没有安全格，返回 `NO_SEED`）。
3. **算出可达距离场 + 聚类前沿**：调用 `geodesic.py` 和 `frontier.py`。
4. **给每个前沿簇找一个“站得稳的观测点”**（锚定）：
   - 取前沿簇里离质心最近的点，再找它 `max_goal_offset (1.0 m)` 内最近的可达安全格作为目标点 `(gwx, gwy)`，目标朝向正对着前沿方向；
   - 跳过黑名单 `blacklist` 半径（`0.5 m`）内的点（已经去过或失败过的点不再去）。
5. **算“信息增益”**（`_visible_unknown`）：
   - 从候选目标点向 360° 发射 **48 条虚拟射线**（长度 = `gain_radius`）；遇到黑墙就停，统计总共能穿看到多少平方米的灰色未知格；
   - 如果能看到的新面积 `< min_gain (0.25 m²)`，说明去了也几乎看不到新东西，直接过滤掉。
6. **按策略打分选出第 1 名**（4 种策略可选）：
   - **`nearest`**：谁走路距离最近去谁（最简单）。
   - **`greedy`**：模仿开源 `explore_lite` 的代价公式：`3.0 × 直线距离 - 1.0 × 前沿长度`。
   - **`utility`**（适合小场地 / 时间紧）：综合看收益和代价
     $$U = G \cdot e^{-0.25 L} \cdot e^{-0.1 |\Delta\theta|}$$
     其中 $G$ 是可见未知面积、$L$ 是走路距离、$|\Delta\theta|$ 是还要转多大角度。并且带**滞回防抖 `hysteresis = 0.7`**：只要旧目标得分还有新第一名的 70% 以上，就先坚持去旧目标，不来回改主意。
   - **`tour`**（默认，适合多房间）：用 `tour.py` 算出遍历所有候选点的总预计时间（距离 ÷ `nominal_speed` + 转弯 ÷ `nominal_turn_speed`），**去排第 1 的那个点**；如果设了限时且 `2 × tour_time > 剩余时间`，说明肯定逛不完，就自动降级切换成 `utility`（抢先去性价比最高的点）！

### 6. `manager.py` — 行为状态机（决定“什么时候出发、什么时候放弃、什么时候回家”）
它只有 3 个状态：**`EXPLORING`（探索中）→ `RETURNING`（返航中）→ `FINISHED`（结束）**。
- **防误判 & 防卡死**：
  - 某个目标**到达了**或**导航失败了** → 拉黑该点周边 `0.5 m`，不再重复去；
  - 连续 **`25 s`（`progress_timeout`）** 挪动不到 **`0.15 m`** → 判定卡住，拉黑当前目标并换下一个；
  - 连续 **`3 次`（`done_confirmations`）** 找不到任何候选前沿 → 才真正判定 `explored`（防止地图闪烁误结束）；
  - 新目标离当前目标不足 **`0.5 m`（`goal_change_dist`）** → 不重复发单，避免 `move_base` 反复打断自己重规划。
- **自动算“什么时候必须掉头回家”**：
  - 如果你设了 `time_limit`（比如 120 s）并开了 `return_home=true`，每秒都会预留回家时间：
    $$\text{预留时间} = \frac{\text{回起点路径长度}}{\text{实测平均速度} \times 0.8} + 15\text{ s}$$
  - 一旦 `已用时间 + 预留时间 >= 限时`，立刻结束探索转入 `RETURNING` 状态，向起点发导航目标（最多重试 `2` 次）。

### 7. `coverage.py` — 纯手工画图与存地图
- 故意没用 OpenCV 或 PIL（防止树莓派等精简环境装不上），自己用 Python 标准库 `struct + zlib` 写了极简 `write_png()`！
- `save_map()` 会写出 `map_server` 标准的 `.pgm`（`205` 灰未知、`254` 白空地、`0` 黑障碍）和 `.yaml`（包含图片文件名、分辨率、左下角原点坐标），所以探索完存下的地图可以直接喂给导航用。

---

## 四、ROS 节点外壳逐文件详解

### 1. `action/Explore.action` — 派单协议
分三段（用 `---` 隔开）：
- **Goal（下发指令）**：`time_limit`（限时）、`return_home`（是否回家）、`save_map_prefix`（存图前缀）
- **Result（最终战报）**：`success`、`returned_home`、`finish_reason`、`explored_area`、`free_area`、`distance`、`duration`、`goals_sent`、`goals_failed`、`map_file`
- **Feedback（实时进度）**：`state`、`elapsed`、`explored_area`、`frontier_count`、`current_goal`

### 2. `scripts/explore_server.py` — 常驻的探索服务器
- 启动时读取 `config/explore.yaml` 的全部参数，创建 `ExplorationManager`，等 `move_base` 就绪后开放 `~explore` Action 服务。
- 收到任务后，先等到 `/map` 和 TF `map → base_footprint` 都有数据，然后**以 `1 Hz`（每秒 1 次）循环**：
  1. 把最新 `/map` 转成 `GridMap`，查 TF 拿到机器人 `(x, y, yaw)`；
  2. 问 `move_base` 上一个目标到了没（`NAV_ACTIVE / SUCCEEDED / FAILED / IDLE`）；
  3. 调用 `self.mgr.update(...)` 拿到指令 `Command`（`GOTO` 就发给 `move_base`，`CANCEL/FINISH` 就取消）；
  4. 调用 `_visualize()` 往 RViz 发 **5 种标记**：
     - 橙色点 = 所有前沿格
     - 绿色球 = 候选目标点
     - 蓝色折线 = `tour` 规划的访问顺序
     - 红色箭头 = 当前正在前往的目标点（返航时指回起点）
     - 紫色扁圆柱 = 起点位置
  5. 发布 Feedback；循环结束后自动调用 `save_map` 和 `write_png` 存下最终地图。

### 3. `scripts/start_explore.py` — 发任务的客户端
- 就是你在终端看到打印 `[EXPLORING] t=0s known=3.3m^2 ...` 的脚本。
- 连接 `explore_server/explore`，发一个 `ExploreGoal`，每 5 秒限频打印一次进度，按 `Ctrl+C` 会触发 `client.cancel_goal` 让车停下，结束时打印战报。

### 4. `scripts/coverage_logger.py` — 行车记录仪
- 每 `0.2 s` 查一次 TF 记录轨迹 `trail` 并计算累计行驶里程 `travelled`（过滤 `< 0.05 m` 抖动）；
- 每 `2.0 s` 往 `~/explore_logs/real_<时间>/coverage.csv` 写一行数据，并渲染一帧 `frames/map_xxxx.png`（带蓝轨迹、紫起点、红当前位置）；
- 退出时用 `matplotlib` 自动画一张 `coverage.png` 面积与里程随时间变化的曲线图。
- **`--reference-area`** 只在这里用于计算 `coverage = 已知面积 / reference_area`，**完全不限制小车探索范围**。

### 5. `scripts/check_setup.py` — 全项体检医生
- 不加参数检查 5 项：`/scan` 频率与有效束、`/odom` 频率、`TF odom → base_footprint`、`TF base_footprint → base_scan`、`/cmd_vel` 有没有订阅者。
- 加 `_full:=true` 会额外检查：`/map`、`TF map → odom`、`/move_base` 和 `/explore_server` 节点是否在运行。

---

## 五、Launch 文件与 Config 参数字典（含我们全部实机改动）

### 1. Launch 文件分工
- **`explore_turtlebot3_real.launch`（我们新增的实机专用入口）**：因为 `explore_slam.launch` 本身不发布 `base_footprint → base_scan` 雷达安装位置 TF，而树莓派也不发它，所以这里专门先引入 `turtlebot3_bringup/launch/turtlebot3_remote.launch`，再引入 `explore_slam.launch`（并把 `use_sim_time` 固定为 `false`、`max_laser_range` 默认设为 `3.5`）。
- **`explore_slam.launch`**：一次性拉起 `slam_toolbox`、`move_base`、`explore_server`、`coverage_logger`、`rviz`。
- **`sim_turtlebot3.launch`**：Gazebo 仿真版（使用 `use_sim_time:=true`）。
- **`baseline_explore_lite.launch`**：把我们的 `explore_server` 换成开源 `explore_lite` 做比赛对比。
- **`explore_server.launch`** / **`robot_bringup_template.launch`**：扩展预留模板。

### 2. 全部 7 个配置文件（哪些我们改过、为什么改）

| 文件 | 关键参数 | 原默认 → **当前实机值** | 通俗解释 |
| --- | --- | --- | --- |
| `costmap_common.yaml` | `footprint` | `robot_radius: 0.18` → **`[[-0.15,-0.15],[-0.15,0.15],[0.15,0.15],[0.15,-0.15]]`** | 改成 30 cm 正方体真实外形（角半径 `0.212 m`） |
| `costmap_common.yaml` | `obstacle_layer.track_unknown_space` | `true` → **`false`** | 避免未知格 `-1` 堵死局部代价地图和旋转恢复（保留 `static_layer` 为 `true`） |
| `costmap_common.yaml` | `inflation_radius` | `0.45`（你小场地可改 **`0.30`**） | 给墙画出的“安全缓冲区”厚度 |
| `global_costmap.yaml` | `transform_tolerance` | `0.5` → **`1.0`** | 容忍 Wi-Fi 偶发延迟最多 1 秒，不轻易报超时 |
| `local_costmap.yaml` | `transform_tolerance` | `0.5` → **`1.0`** | 同上（局部地图是车周围 `3×3 m` 随车移动窗口） |
| `move_base.yaml` | `clearing_rotation_allowed` | `true` → **`false`** | 防止 DWA 偶发无解时死循环原地自转 |
| `dwa_local_planner.yaml` | `max_vel_x/trans`, `max_vel_theta` | `0.30 / 1.2` → **`0.18 / 1.0`** | 限速适应 TurtleBot3，降低转弯打滑与建图重影 |
| `dwa_local_planner.yaml` | `acc_lim_x/trans`, `acc_lim_theta` | `1.0 / 2.5` → **`0.6 / 1.5`** | 启停更柔和，让里程计和雷达帧更稳 |
| `dwa_local_planner.yaml` | `xy_goal_tolerance` / `yaw_goal_tolerance` | `0.15` / `3.14` | 到点差 15 cm 就算到达，不纠结朝向（省掉原地拧来拧去） |
| `explore.yaml` | `robot_radius` | `0.25` → **`0.28`**（小场地可试 **`0.24`**） | 探索目标必须比 `0.212 m` 对角半径更大才安全 |
| `explore.yaml` | `nominal_speed` | `0.25` → **`0.14`** | 估算 TSP 耗时用的平均速度，贴近实车 |
| `explore.yaml` | `gain_radius` | `2.5`（小场地可改 **`1.8`**） | 信息增益射线长度（需 ≤ 雷达量程） |
| `slam_toolbox_async.yaml` | `max_laser_range` | `8.0` → **`3.5`** | 匹配 LDS-01 雷达实际量程 |
| `slam_toolbox_async.yaml` | `map_update_interval` | `1.0` | 每 1 秒刷新一次地图（前沿探索需要新地图） |
| `slam_toolbox_async.yaml` | `minimum_travel_distance/heading` | `0.2` / `0.2` | 每走 `0.2 m` 或转 `0.2 rad` 插入一帧扫描 |

---

## 六、配套的 3 个一键脚本是干嘛的？

- **`setup_tb3_network.sh`**：自动探测 PC 端 IP 和主机名，幂等更新 PC 与树莓派两边的 `/etc/hosts` 和 `~/.bashrc`（托管在 `# >>> TB3_NETWORK_SETUP >>>` 块里），并开启树莓派 SSH 开机自启与必要校时。
- **`start_tb3_nav.sh`**：用建好的地图单独跑导航（已修正实验 PDF 第 5 页少写一个 `3` 的笔误：`turtlebot_navigation` → `turtlebot3_navigation`）。
- **`tb3_auto_explore_all_in_one.sh`**：按压缩包 SHA256 自动判断是否需要解压编译（`setup`）；运行阶段（`run`）自动做 PC 校时、旧节点冲突检测、起 `roscore`、等树莓派上线、查电池电压（`< 11.2 V` 告警）与雷达近点自遮挡、启动探索和 `check_setup.py _full:=true`，等你按回车确认安全后才启动 `start_explore.py`，退出时自动清理本次进程。

---

## 七、重点！为什么刚才「成功建图，但效果不太好」？

对照我们今天亲眼看到的现象和代码，建图不够好主要是下面 **5 个原因** 叠加导致的：

1. **LDS-01 雷达把超量程/无反射返回为 `0.0`（最大视觉原因！）**
   - 我们在实机 `/scan` 里实测过：**360 束里有多达 `163` 束是 `0.0`**（不是 `inf`）！
   - `slam_toolbox` 和 `costmap_2d` 认为 `0.0 < range_min (0.12)`，会**直接忽略**这些光束——所以射线没扫到的地方始终是灰色 `-1`，导致地图边缘变成**放射状锯齿**、已知区域碎成一块块。
   - **改善办法**：场地尽量用实墙/不反光纸箱围出在 `3.5 m` 内的边界（少对着玻璃、黑吸光面或大空旷走廊）。长期可以在树莓派/PC 加一个极小滤波节点，把无效 `0.0`（注意仅当确认不是 `< 0.12 m` 近距遮挡）转成 `range_max + 0.01` 或 `inf` 再送给 SLAM。

2. **OpenCR 固件是 `TB3 Burger`，而环境变量设的是 `waffle_pi`（重影/比例歪的关键！）**
   - 实机 OpenCR 日志明确写着：`This core(v1.2.2) is compatible with TB3 Burger`，而两边 `~/.bashrc` 都是 `TURTLEBOT3_MODEL=waffle_pi`。
   - 这会让 PC 端 `turtlebot3_remote.launch` 加载的雷达安装偏移（URDF）和实物不一致，小车一转弯激光点就会“错位重影”！
   - **改善办法**：目视确认实物并统一！试一次在运行脚本时加 `--model burger`，对比两张地图的重影情况。

3. **Wi-Fi 热点延迟与抖动（哪怕现在通了）**
   - 手机热点之前实测空载延迟都 `54–109 ms`（尖峰 `387 ms`），跑起来时位姿时间戳和激光到达时间会错开，导致墙线发虚、双层墙。
   - **改善办法**：换**独立 Wi-Fi 路由器**（最好 PC 插网线），并确认树莓派跑了 `sudo iw dev wlan0 set power_save off`。

4. **`slam_toolbox` 建图粒度与转弯采样**
   - 当前 `minimum_travel_distance: 0.2`、`minimum_travel_heading: 0.2`、`map_update_interval: 1.0` 对大场地合适，但**小场地（比如 6 m²）走 0.9 m 一共才插入了 ~5 帧扫描**，地图自然不够精细、不够密实！
   - **改善办法**：小场地可以把 `config/slam_toolbox_async.yaml` 改成：
     - `minimum_travel_distance: 0.1`
     - `minimum_travel_heading: 0.1`
     - `resolution: 0.05`（不变）
     同时把速度再放慢一点（`max_vel_x: 0.12`、`max_vel_theta: 0.7`），墙面立刻会直很多、干净很多。

5. **小场地本身太小，车几乎没怎么走就判定结束了**
   - 刚才那次 `distance=0.9m, time=34s` 就把可见前沿全部扫完回家了——因为雷达半径 `3.5 m` 站在中间转一圈就几乎全看完了，没有机会绕墙做**回环闭合（loop closing）**来拉直地图。
   - **改善办法**：摆几个**有遮挡的隔断/纸箱障碍物**，调小 `max_laser_range`（如 `2.5`）和 `gain_radius`（如 `1.8`），让车真的绕着障碍走一圈回来，地图质量会肉眼可见地变好！

---

## 八、对症调参速查表（直接照着改）

| 你看到的地图问题 | 最先改哪个地方 |
| --- | --- |
| 墙体变成两层 / 重影 / 歪掉 | 先核对 `--model burger`；降速 `dwa_local_planner.yaml`（`max_vel_x: 0.12`, `max_vel_theta: 0.7`）；换路由器降 Wi-Fi 延迟 |
| 地图有放射状灰色锯齿 | 确认场地四面 ≤ 3.5 m 且无玻璃/黑色吸光墙；检查是不是 `0.0` 无返回射线太多 |
| 地图太稀疏、细节糊 | 把 `slam_toolbox_async.yaml` 的 `minimum_travel_distance` 和 `minimum_travel_heading` 从 `0.2` 改为 `0.1` |
| 窄通道进不去、小角落漏探 | `costmap_common.yaml` 的 `inflation_radius: 0.30`；`explore.yaml` 的 `robot_radius: 0.24` |
| 车在小场地一动不动或刚走两步就回家 | 检查前沿是否全被过滤，试试 `--strategy utility` 并把 `explore.yaml` 的 `min_gain` 降到 `0.15` |
| 返航时停偏了没回到原点 | 正常现象（小场地重影+误差累积）；先把上面重影问题修好，返航精度自然会提高 |

---

## 九、建议的小白上手 3 个小实验

1. **在 RViz 里逐个勾选/取消显示项**：依次开关 `Map`、`LocalCostmap`、`LaserScan`、`Frontiers`、`ExploreGoal`，亲眼对照“橙点前沿、绿球候选、蓝线顺序、红箭头目标、紫柱起点”到底对应代码里的哪个变量。
2. **只改一个参数看对比**：先用当前配置跑一次保存为 `map_a`，再只把 `dwa_local_planner.yaml` 的速度降到 `0.12 / 0.7`、把 `slam_toolbox_async.yaml` 采样改 `0.1 / 0.1` 跑一次保存为 `map_b`，直接对比两张 `.png` 地图。
3. **打开 `scripts/start_explore.py` 和 `src/auto_explore/manager.py` 对照终端日志读一遍**：你在终端看到的每一行 `[EXPLORING] t=6s known=4.1m^2 frontiers=9 goal=(0.48, 0.39)`，就是 `start_explore.py` 第 31–34 行打印出来的，里面每个数字都能一路顺着追回 `grid.py`、`frontier.py` 和 `planner.py`。
