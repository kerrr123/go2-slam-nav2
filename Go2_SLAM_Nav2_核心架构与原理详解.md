# 宇树 Go2 纯 2D 激光建图（SLAM）与 Nav2 自主导航：核心架构与原理吃透指南

> **适用项目**：`~/go2slam`（基于 `unitree-go2-slam-toolbox`，已完成纯 2D 激光 Nav2 导航补齐与实机调优）  
> **运行架构**：Windows WSL2（Ubuntu 22.04 + ROS 2 Humble）跨网线 CycloneDDS 联调宇树 Go2 实机  
> **传感器配置**：仅使用 Go2 原装下巴 **4D L1 激光雷达** + **内置 IMU**（不依赖外部深度相机）

---

## 一、用一句话看懂整个系统在干什么

如果把机器狗当成一个闭着眼睛走进陌生办公楼的人，整套 ROS 2 系统就是帮它装上了 **“眼睛、平衡感、记路本、大脑和双腿翻译官”**：

1. **底层通信（CycloneDDS）**：把 Go2 硬件里的传感器数据（雷达点云、姿态、电机角度）通过网线实时传给 WSL2，同时能把控制指令传回给狗。
2. **驱动翻译层（`go2_driver`）**：Go2 讲的是宇树自己的“方言”（`/lf/sportmodestate`、`/lf/lowstate`、`/utlidar/robot_pose`），`go2_driver` 把它们翻译成 ROS 2 通用的“普通话”（`/odom`、`/imu`、`/joint_states`、TF 坐标）。
3. **感知降维层（`go2_perception`）**：Go2 的 4D L1 是 3D 螺旋扫描雷达，单帧点云很稀疏。我们先把最近 25 帧点云“叠在一起变厚”，再拦腰切出一层高度（0.1m~0.5m）拍扁成标准 2D 激光 `/scan`。
4. **两条业务主线（二选一运行）**：
   - **建图模式（`slam_toolbox`）**：你用遥控器带它绕楼走一圈，它边走边把 `/scan` 拼成 2D 地图，最后存成 `.pgm` + `.yaml`。
   - **导航模式（`go2_navigation2`）**：加载存好的地图，用 `AMCL` 搞清楚“我现在在地图哪儿”，用全局/局部代价地图画避障区，再用 `Nav2` 算路径和速度 `/cmd_vel`。
5. **安全控制桥接（`go2_twist_bridge`）**：把 Nav2 算出的 `/cmd_vel` 速度指令限幅、加看门狗保护，再翻译成宇树运控指令 `/api/sport/request` 让狗迈腿走。

---

## 二、系统总体架构与数据流图

### 2.1 建图模式（Mapping）数据流

```mermaid
flowchart LR
    subgraph Go2["宇树 Go2 实机 (192.168.123.161)"]
        L1["4D L1 雷达<br/>/utlidar/cloud_deskewed<br/>/utlidar/robot_pose"]
        SPORT["运控与底层状态<br/>/lf/sportmodestate<br/>/lf/lowstate"]
    end

    subgraph Driver["驱动与感知层 (WSL2)"]
        DRV["go2_driver::driver<br/>发布 /odom + TF(odom->base_footprint)<br/>发布 /joint_states"]
        F2L["footprint_to_link<br/>发布 TF(base_footprint->base_link)"]
        IMU["lowstate_to_imu<br/>四元数重排 -> /imu"]
        EKF["robot_localization (EKF)<br/>融合 /odom + /imu -> /odometry/filtered"]
        ACC["cloud_accumulation<br/>25帧滑窗累积 + Z轴过滤 -> /trans_cloud"]
        P2L["pointcloud_to_laserscan<br/>odom转base_footprint -> 2D /scan"]
    end

    subgraph SLAM["建图与保存"]
        ST["slam_toolbox (online_async)<br/>扫描匹配 + 回环检测<br/>发布 /map + TF(map->odom)"]
        SAVER["map_saver_cli<br/>保存 go2_map.pgm / .yaml"]
    end

    L1 --> DRV
    L1 --> ACC
    SPORT --> DRV
    SPORT --> F2L
    SPORT --> IMU
    DRV --> EKF
    IMU --> EKF
    ACC --> P2L
    DRV -. "TF: odom->base_footprint" .-> P2L
    P2L --> ST
    DRV -. "TF: odom->base_footprint" .-> ST
    ST --> SAVER
```

### 2.2 导航模式（Nav2 Navigation）数据流

```mermaid
flowchart LR
    subgraph Sensing["实时感知与底层 (WSL2)"]
        GO2["Go2 实机数据流"] --> DRV["go2_driver<br/>/odom + TF(odom->base_footprint)"]
        GO2 --> PERC["go2_perception<br/>4D L1 -> 2D /scan"]
    end

    subgraph Loc["定位层 (lifecycle_manager_localization)"]
        MS["map_server<br/>加载 go2_map.yaml -> /map"]
        AMCL["amcl 粒子滤波定位<br/>比对 /scan 与 /map<br/>发布 TF(map->odom)"]
    end

    subgraph Nav["导航决策与控制层 (lifecycle_manager_navigation)"]
        BT["bt_navigator<br/>行为树总控大脑"]
        PLAN["planner_server + global_costmap<br/>A* 全局路径规划"]
        CTRL["controller_server + local_costmap<br/>RotationShim(先原地转身)<br/>+ DWBLocalPlanner(前向避障)"]
        SM["velocity_smoother<br/>加速度平滑 -> /cmd_vel"]
        BEH["behavior_server<br/>卡死恢复: spin/backup/wait"]
    end

    subgraph Act["执行层 (受 enable_twist_bridge 开关控制)"]
        TB["go2_twist_bridge<br/>硬限幅 + 0.5s看门狗<br/>-> /api/sport/request"]
    end

    MS --> AMCL
    MS --> PLAN
    PERC --> AMCL
    PERC --> PLAN
    PERC --> CTRL
    DRV -. "TF & /odom" .-> AMCL
    DRV -. "TF & /odom" .-> CTRL
    AMCL -. "TF: map->odom" .-> PLAN
    BT --> PLAN
    BT --> CTRL
    BT --> BEH
    CTRL -- "/cmd_vel_nav" --> SM
    SM -- "/cmd_vel" --> TB
    BEH -- "/cmd_vel" --> TB
    TB --> GO2
```

---

## 三、工作空间目录速览（代码都在哪儿）

| 功能包 | 路径 | 核心职责（通俗版） |
|---|---|---|
| `go2_driver` | `~/go2slam/src/base/go2_driver` | **翻译官**：把宇树私有话题变成标准 `/odom`、`/imu`、`/joint_states` 和 `odom->base_footprint->base_link` TF |
| `go2_twist_bridge` | `~/go2slam/src/base/go2_twist_bridge` | **油门刹车安全阀**：把 `/cmd_vel` 转成宇树 `/api/sport/request`，带速度硬限幅和 0.5s 失联自动停步 |
| `go2_core` | `~/go2slam/src/base/go2_core` | **建图总控 + EKF 融合**：包含建图入口 `go2_start.launch.py` 和 `robot_localization` 配置文件 |
| `go2_description` | `~/go2slam/src/go2_description` | **机器狗 3D 模型（URDF）**：提供各关节和传感器之间的静态位置关系（`robot_state_publisher`） |
| `go2_perception` | `~/go2slam/src/go2_perception` | **3D 变 2D 眼睛**：`cloud_accumulation`（25帧点云累积）+ `pointcloud_to_laserscan_node`（拍扁成 `/scan`） |
| `go2_slam` | `~/go2slam/src/go2_slam` | **画图员**：`slam_toolbox` 参数配置与启动文件 |
| `go2_navigation2` | `~/go2slam/src/go2_navigation2` | **自动驾驶大脑**：Nav2 全家桶启动文件 `go2_nav2.launch.py` 与完整参数 `nav2_params.yaml` |
| `maps` | `~/go2slam/maps` | **地图仓库**：保存好的 `go2_map.pgm`/`.yaml`（给 AMCL）和 `.posegraph`/`.data`（给 slam_toolbox 定位） |

---

## 四、必须吃透的 8 个核心知识点

### 知识点 1：ROS 2 的灵魂 —— TF 坐标系树（REP-105 规范）

在机器人里，**所有传感器数据、地图、路径，只有在统一到同一套坐标系下才能算数**。本项目的完整 TF 树是一条严格的单亲链表（每个子坐标系只能有一个父节点）：

```mermaid
flowchart TD
    MAP["map (世界固定地图原点)"] -->|"建图: slam_toolbox 发布<br/>导航: amcl 发布<br/>(消除累计漂移，允许微跳)"| ODOM["odom (开机里程计原点)"]
    ODOM -->|"go2_driver::driver 发布<br/>(局部连续平滑，长期会漂移)"| BF["base_footprint (狗在地面投影中心)"]
    BF -->|"footprint_to_link 动态发布<br/>z = body_height + 0.057m"| BL["base_link (狗机身几何中心)"]
    BL -->|"lowstate_to_imu 发布"| IMU["imu (IMU 坐标系)"]
    BL -->|"robot_state_publisher (URDF静态发布)"| LIDAR["utlidar_lidar (下巴 L1 雷达)"]
    BL -->|"robot_state_publisher + /joint_states"| LEGS["12个腿部关节 (FL/FR/RL/RR)"]
```

> [!IMPORTANT]
> **新手最常问：为什么要有 `map` 和 `odom` 两个看似重合的世界坐标系？**
> - **`odom -> base_footprint`** 像“蒙眼记步数”：短时间非常平滑连续（绝不跳变），适合给底层控制器（DWB）做实时速度闭环；但走久了必然有累计误差。
> - **`map -> odom`** 像“每隔一秒睁眼看墙校准位置”：由 `slam_toolbox` 或 `amcl` 发布，专门用来**吞掉 `odom` 的累计漂移**，让机器狗在全局地图里始终精准，但校准瞬间会有微小跳变。
> - 两者拆分后，**局部控制看 `odom`（稳）**，**全局规划看 `map`（准）**，完美兼得！

> [!TIP]
> **为什么本项目统一把 `base_footprint` 作为 2D 建图与导航的基底？**
> 机器狗走路时身体会上下起伏、俯仰摇晃（`base_link` 会晃）。而 `base_footprint` 是狗正下方贴着地面的平面投影点，2D 激光 `/scan`、2D 建图、2D 代价地图全都绑定在 `base_footprint` 上，天然过滤掉机身高度变化的影响。

---

### 知识点 2：底层驱动 `go2_driver` 里藏着哪些细节？

1. **雷达位姿换算为机身地面中心（`driver.cpp`）**：
   - Go2 原生 `/utlidar/robot_pose` 给的是**下巴雷达**的位姿，而雷达装在机身中心前方 `0.28945 m` 处。
   - 所以代码里做了平移换算：`x_base = x_lidar - 0.28945`，`z_base = z_lidar - body_height_`。
   - 同时订阅 `/lf/sportmodestate`，把真实线速度 `vx, vy` 和角速度 `yaw_speed` 填入 `/odom` 的 `twist` 字段（这是我们排错修复的关键点，供 Nav2 控制器做运动学估计）。
2. **动态机身高度（`footprint_to_link.cpp`）**：
   - 订阅 `/lf/sportmodestate` 的 `body_height`，加上 URDF 偏置 `0.057m`，以 10 Hz 发布 `base_footprint -> base_link`，所以你在 RViz2 里能看到狗趴下和站起。
3. **宇树四元数格式陷阱（`lowstate_to_imu.cpp`）**：
   - **宇树 SDK 的四元数顺序是 `[w, x, y, z]`**，而 **ROS 2 标准 `sensor_msgs/Imu` 是 `[x, y, z, w]`**！
   - 代码中专门做了重排：`orientation.w = quat[0]`，`x/y/z = quat[1/2/3]`，否则姿态会完全错乱。
4. **本地时间戳统一**：
   - Go2 狗端系统时钟和 WSL2 电脑时钟可能存在偏差；`driver`、`lowstate_to_imu`、`cloud_accumulation` 统一使用 WSL2 本地 `this->now()` 打时间戳，保证了 `/scan` 与 TF 的时间差在 `0.06s` 以内，彻底避免 TF `Extrapolation Error`（外推报错）。

---

### 知识点 3：为什么 4D L1 点云要“先累积、再切片”？

普通单线激光雷达（如思岚 A1）一圈扫出几百个稠密平面点；但宇树 4D L1 是 **非重复螺旋扫描 3D 雷达**，单帧 15 Hz 点云在某个高度切面上只有零星几个点，直接转 2D 激光会导致墙面“虚线漏风”，建图和避障效果极差。

本项目 `go2_perception` 用了两步流水线解决：
1. **`cloud_accumulation`（点云滑窗累积）**：
   - 订阅 `/utlidar/cloud_deskewed`（Go2 内部已经做好运动去畸变、并转到 `odom` 坐标系的点云）。
   - 维护一个长度为 **25 帧** 的滑动队列（先进先出），合并 25 帧点云并过滤出高度 `z ∈ [0.2m, 0.8m]` 的点（既去掉地面反光噪点，又去掉天花板），每 25ms 发布为 `/trans_cloud`（`frame_id: odom`）。
   - *副作用提示*：因为攒了 25 帧（约 1.6 秒），建图时如果快速甩头，历史点云就会产生重影——这就是为什么建图必须**慢速平稳走、慢速转弯**。
2. **`pointcloud_to_laserscan_node`（3D 拍扁为 2D）**：
   - 利用 TF 把 `/trans_cloud` 从 `odom` 转换到 `base_footprint`。
   - 再筛出相对地面高度 `0.1m ~ 0.5m` 的障碍点，按 `0.5°`（`0.0087 rad`）分辨率投影到 360° 平面圆上，取每个角度上**最近的一个点**作为激光距离，输出 `/scan`（有效距离 `0~10m`）。

---

### 知识点 4：`slam_toolbox` 2D 建图原理与调优要点

`slam_toolbox` 是 ROS 2 目前最主流的 **基于图优化（Graph-SLAM）的 2D 激光建图算法**：
- **前端（Scan Matching）**：把最新一帧 `/scan` 和附近的历史子图做相关性匹配，算出精准的位姿增量，修正里程计误差。
- **后端（Pose Graph + 回环检测）**：每走 `minimum_travel_distance: 0.15m` 或转 `0.2 rad` 插入一个关键帧节点；当你绕走廊回到曾经走过的地方时，识别出“这儿我来过（Loop Closure）”，瞬间把整条走廊的累计漂移拉平闭环！
- **两种存图格式的区别**：
  - `go2_map.pgm` + `go2_map.yaml`：纯 2D 栅格图片（白=空闲、黑=障碍、灰=未知，分辨率 `0.05 m/像素`），给 Nav2 的 `map_server` 和 `AMCL` 用。
  - `go2_map_serialized.posegraph` + `.data`：保留了完整拓扑位姿图，供 `slam_toolbox` 切换为 `mode: localization` 时直接继续定位或增量建图。

---

### 知识点 5：Nav2 导航栈 4 大核心模块（如何把狗安全送到目的地）

Nav2 采用 **Lifecycle（生命周期）管理**，由两个管家分别负责激活：
- `lifecycle_manager_localization`：管理 `map_server`、`amcl`
- `lifecycle_manager_navigation`：管理 `controller_server`、`smoother_server`、`planner_server`、`behavior_server`、`bt_navigator`、`waypoint_follower`、`velocity_smoother`

#### ① AMCL 定位（解决“我在哪儿”）
- 本质是 **蒙特卡洛粒子滤波**：在地图上撒几百到两千个“猜测位姿（绿箭头）”，每收到一帧 `/scan` 就比对“如果狗在这个位置，雷达看到的墙和地图吻不吻合”，吻合的粒子权重高、存活繁殖，不吻合的被淘汰。
- **为什么需要点 `2D Pose Estimate`？** 刚启动时 AMCL 不知道狗在楼里哪个房间，点一下就是把粒子撒在真实位置附近，几秒内快速收敛并开始发布 `map -> odom`。
- **关键参数**：Go2 能全向移动，因此选用 `nav2_amcl::OmniMotionModel`（全向运动模型）。

#### ② 全局 & 局部代价地图（Costmap 2D：解决“哪儿不能撞”）
代价地图把每个 5cm 网格打上 `0~254` 的“危险分”：
- **三层叠加**：
  1. `StaticLayer`（静态层，仅全局代价地图）：直接来自 `go2_map.yaml` 的墙壁。
  2. `ObstacleLayer`（障碍物层，全局+局部都有）：把实时 `/scan` 打到的临时障碍（人、椅子、纸箱）实时标黑（`marking: True`），人走开后射线扫过自动擦除（`clearing: True`）。
  3. `InflationLayer`（膨胀层）：把障碍物向外“长胖一圈”作为安全缓冲带。
- **膨胀层核心参数（刚调优过）**：
  - `footprint: [ [0.35, 0.18], [0.35, -0.18], [-0.35, -0.18], [-0.35, 0.18] ]`：Go2 实际尺寸 `0.70m × 0.31m`，左右各留 2.5cm 余量。
  - `inflation_radius: 0.35`：膨胀外圈半径 35cm（太大容易封死窄门）。
  - `cost_scaling_factor: 5.0`：数值越大，离开墙面后危险分衰减越快，走廊中间白色通行区更宽敞。

#### ③ 全局规划（`planner_server`）与局部控制（`controller_server`）
- **全局规划（看大局）**：用 `NavfnPlanner`（开启 `use_astar: true`），在 `global_costmap` 上用 A* 算法搜出从当前位置到目标点的全局最优红线；前方走廊被堵时会自动重规划绕路。
- **局部控制（走好脚下每一步）**：本项目采用 **双层组合控制器**：
  1. **外层：`RotationShimController`（先原地转身控制器）**  
     当规划路径与狗头朝向夹角 `> 0.60 rad`（约 34°）时，**先让狗原地平稳转身（`0.55 rad/s`）对准路径**，同时检查转身 0.5 秒内会不会扫到障碍物；对准后再把控制权交给内层 DWB。
  2. **内层：`DWBLocalPlanner`（动态窗口前向避障）**  
     在速度空间 `(vx, vy, wz)` 内采样多组候选速度（`vx ∈ [0, 0.35]` 禁止巡航倒车、`vy ∈ [-0.06, 0.06]` 微量侧步避障、`wz ∈ [-0.55, 0.55]`），前向模拟 1.8 秒后的轨迹，用 7 个打分器（`BaseObstacle` 避障、`PathAlign` 贴路径、`GoalDist` 近目标等）选出总分最高的一组速度。
- **速度平滑（`velocity_smoother`）**：
  - 接收 `controller_server` 发出的 `/cmd_vel_nav`，按加速度限制平滑滤波后以 20 Hz 发到 `/cmd_vel`，防止速度阶跃导致机器狗猛顿。

#### ④ 行为树总控（`bt_navigator`）与恢复机制（`behavior_server`）
- `bt_navigator` 就像“项目经理”，按固定节拍调度：算全局路径 → 调控制器跟踪 → 如果 12 秒内移动不足 `0.35m`（`SimpleProgressChecker` 判定卡住）→ 清空局部代价地图重新规划 → 若仍受阻则调用 `behavior_server` 执行原地旋转/小幅后退/等待恢复。

---

### 知识点 6：安全控制桥接 `go2_twist_bridge` 的三道保险

实机调试绝不能把未受保护的 `/cmd_vel` 直接怼给机器狗，本项目做了 3 层防护：
1. **Launch 启动物理闸门（`enable_twist_bridge`）**：默认 `false`（空载干跑），只在确认 RViz2 定位、代价地图、路径、`/cmd_vel` 数值全部正常后，才设为 `true` 接通实机。
2. **C++ 底层硬限幅**：在 `twist_bridge.cpp` 里用 `std::clamp` 写死绝对天花板（`vx ≤ 0.45 m/s`、`vy ≤ 0.25 m/s`、`wz ≤ 0.70 rad/s`），就算上层算法发疯也不会冲刺。
3. **0.5 秒看门狗自动停步**：如果超过 `0.5s` 没收到新的 `/cmd_vel`（比如 WSL2 卡顿、节点崩溃或你按了 `Ctrl+C`），定时器立刻发送 `ROBOT_SPORT_API_ID_BALANCESTAND` 让机器狗切回原地平衡站立，绝不飞车。

---

### 知识点 7：跨设备 CycloneDDS 通信与 QoS 核心概念

- **为什么用 CycloneDDS？** 宇树 Go2 底层 SDK2 原生基于 CycloneDDS，通过 `~/go/unitree_ros2-master/setup.sh` 设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 并绑定 `eth0`（`192.168.123.77/24`）即可与 Go2（`192.168.123.161`）零配置互通。
- **为什么同网段不能同时跑两套导航/TF？** ROS 2 默认都在 `ROS_DOMAIN_ID=0` 广播，同一话题/TF 如果有两个来源同时发（比如狗端 Orin 自启的 `go2-patrol-*` 服务和 WSL2 的 `go2slam`），`/tf` 会在两个位姿之间剧烈闪烁，建图和导航必然崩溃。
- **什么是 QoS（服务质量）？** 例如雷达高频传感器常采用 `BEST_EFFORT`（允许丢包换低延迟），而地图 `/map` 必须采用 `RELIABLE + TRANSIENT_LOCAL`（可靠传输 + 持久化，哪怕节点晚启动也能立刻收到最后一张地图）。

---

### 知识点 8：本次实战踩过的 6 个经典真机深坑复盘（含金量最高！）

| 序号 | 遇到的现象 | 真正根因 | 解决方案 |
|---|---|---|---|
| 1 | 还没启动建图，`/tf`、`/odom`、`/map` 就有数据 | 狗端 Orin 自启了 `go2-patrol-sensors.service` 和 `go2-patrol-web.service`，且停服后 WSL2 本地 `ros2 daemon` 还有缓存 | `sudo systemctl stop` 停掉狗端冲突服务 + `ros2 daemon stop` 清缓存 |
| 2 | 原仓库半成品 `go2_nav2.launch.py` 启动报错、RViz2 弹不出 | ① `nav2_params.yaml` 有两个 Humble 插件名拼写错误；② 子 launch 的 `use_rviz:=false` 在 ROS 2 共享作用域覆盖了外层同名参数；③ 两个 `lifecycle_manager_navigation` 重名 | 修正插件名、拆分为 `lifecycle_manager_localization`、外层开关改名为 `use_nav2_rviz` |
| 3 | 原配置局部代价地图完全标不出障碍物 | 原配置用 `VoxelLayer` 且 `origin_z: 0.2`，而 2D `/scan` 的高度 `z = 0.0 < 0.2`，点全被扔掉了 | 局部代价地图改为纯 2D `ObstacleLayer` |
| 4 | 走廊和窄门被紫粉色膨胀带堵死，规划器疯狂绕远路 | `inflation_radius: 0.55` 太大、`cost_scaling_factor: 3.0` 衰减太慢 | 调整为 `inflation_radius: 0.35`、`cost_scaling_factor: 5.0`、精准矩形 `footprint` |
| 5 | 目标点标在狗身后，狗不转身而是侧身倒退回去 | DWB 开启了 `min_vel_x: -0.15` 且无原地转身前置控制器，短视评估觉得直接倒车更快 | 设 `min_vel_x: 0.0`、`vy ∈ [-0.06, 0.06]`，外层包裹 `RotationShimController` |
| 6 | 加上 `RotationShimController` 后，目标在身后狗原地僵住不动 | **极隐蔽底层坑**：`driver.cpp` 没给 `/odom` 填 `twist`（永远是 0），闭环转身每帧算出 `wz = 0 + 1.2/15 = 0.08 rad/s`，低于 Go2 起步死区，狗根本迈不开腿 | 修复 `driver.cpp` 填充真实 `velocity/yaw_speed`，同时给 `RotationShimController` 设 `closed_loop: false` + `max_angular_accel: 3.2` |

---

## 五、日常使用速查命令卡片

> [!TIP]
> 每次新开 WSL2 终端，务必先执行这两行加载环境：
> ```bash
> source ~/go/unitree_ros2-master/setup.sh
> source ~/go2slam/install/setup.bash
> ```

| 场景 | 执行命令 |
|---|---|
| **0. 停掉狗端冲突服务**（狗重启后若需用 WSL2 跑） | SSH 登狗端执行：`sudo systemctl stop go2-patrol-web.service go2-patrol-sensors.service` |
| **1. 启动 2D 建图** | `ros2 launch go2_core go2_start.launch.py use_slamtoolbox:=true` |
| **2. 保存 2D 地图**（建图终端别关） | `ros2 run nav2_map_server map_saver_cli -f ~/go2slam/maps/go2_map --ros-args -p save_map_timeout:=10.0` |
| **3. 启动 Nav2 空载安全测试**（断开控制桥接） | `ros2 launch go2_navigation2 go2_nav2.launch.py enable_twist_bridge:=false` |
| **4. 启动 Nav2 真机自主导航**（接通控制桥接） | `ros2 launch go2_navigation2 go2_nav2.launch.py enable_twist_bridge:=true` |
| **5. 修改 C++ 代码后快速编译** | `cd ~/go2slam && colcon build --symlink-install --packages-select <包名>`（改 `.yaml` / `.launch.py` 无需编译） |
| **6. 排查 TF 与话题常用三件套** | `ros2 node list --no-daemon` / `ros2 topic info -v /cmd_vel` / `ros2 run tf2_ros tf2_echo map base_footprint` |

---

## 六、检验是否真正吃透：5 道自测思考题

合上文档，如果下面 5 个问题你都能用自己的话流畅讲明白，说明你已经彻底吃透了这套系统：

1. 如果你在 RViz2 里看到机器人模型能动、但全局代价地图和 `/scan` 对不上，你应该依次检查哪几条 TF 和哪个节点？
2. 为什么建图时 `map -> odom` 由 `slam_toolbox` 发布，而导航时要关闭 `slam_toolbox`、改由 `amcl` 发布？如果两者同时开会怎样？
3. 当你站在机器狗面前挡住去路，从 4D L1 激光打到你身上，到机器狗最终绕开你，数据一共经过了哪几个节点和话题？
4. 为什么单纯在 `nav2_params.yaml` 里调大 `max_vel_x` 到 `1.0 m/s`，机器狗实际最高也只能跑到 `0.45 m/s`？（提示：安全架构设计）
5. 如果换了一个更窄的新办公室走廊，导航总报规划失败，你会优先调整哪 3 个参数，各自怎么改？
