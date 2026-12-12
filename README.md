# Unitree Go2 纯 2D 激光建图（SLAM）与 Nav2 自主导航

本项目基于 ROS 2 Humble 与宇树 Unitree Go2 **原装 4D L1 激光雷达 + 内置 IMU**（无需外部深度相机），实现了从底层数据桥接、3D 点云累积转 2D 激光、EKF 里程计融合、`slam_toolbox` 2D 建图到 **Nav2 全栈自主导航与真机安全控制** 的完整闭环。

> 📖 **深度学习与原理手册**：详见 [Go2_SLAM_Nav2_核心架构与原理详解.md](./Go2_SLAM_Nav2_核心架构与原理详解.md)（含完整架构 Mermaid 图、TF 树解析、代码级流程与实机踩坑复盘）。

---

## ✨ 主要功能与改进

- **底层驱动与状态转换（`go2_driver`）**：
  - 将 Go2 原生 `/utlidar/robot_pose`、`/lf/sportmodestate`、`/lf/lowstate` 转换为标准 `/odom`（含真实 `twist` 速度与 `yaw_speed`）、`/imu`（四元数 `[w,x,y,z] -> [x,y,z,w]`）、`/joint_states` 与 `odom -> base_footprint -> base_link` TF 链。
- **4D L1 感知降维（`go2_perception`）**：
  - 25 帧滑动窗口点云累积（`cloud_accumulation`）+ Z 轴切片，转换为标准 2D `/scan`。
- **2D 建图（`go2_core` + `go2_slam`）**：
  - 集成 `robot_localization`（EKF）与 `slam_toolbox` 在线异步建图，支持回环检测与 `.pgm/.yaml` 地图保存。
- **纯 2D 激光 Nav2 自主导航（`go2_navigation2`）**：
  - 独立 `lifecycle_manager_localization`（`map_server` + 全向 `AMCL`）与 `lifecycle_manager_navigation`。
  - 全局/局部代价地图均采用纯 2D `ObstacleLayer` + `InflationLayer`，贴合 Go2 实际矩形轮廓（`0.70m × 0.36m`）。
  - 采用 **`RotationShimController` + 前向 `DWBLocalPlanner`** 双层控制：目标在身后时自动先原地平稳转身对准路径再前进，杜绝侧身倒退。
- **真机安全控制桥接（`go2_twist_bridge`）**：
  - 支持 `enable_twist_bridge:=false` 空载干跑验证（仅在 RViz2 检查定位、代价地图、路径规划与 `/cmd_vel`）。
  - 内置底层速度硬限幅（`vx ≤ 0.45 m/s, vy ≤ 0.25 m/s, wz ≤ 0.70 rad/s`）与 **0.5 秒超时自动停步（`BALANCESTAND`）** 看门狗保护。

---

## 🛠️ 环境依赖

- Ubuntu 22.04（支持物理机或 Windows WSL2）+ ROS 2 Humble
- 已配置宇树 ROS 2 CycloneDDS 环境（如 `unitree_ros2` 提供 `unitree_go` / `unitree_api`）
- 安装 ROS 2 依赖包：
  ```bash
  sudo apt update && sudo apt install -y \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-pointcloud-to-laserscan \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-xacro \
    ros-humble-joint-state-publisher
  ```

---

## 🚀 编译与使用

### 1. 编译工作空间
```bash
source /opt/ros/humble/setup.bash
source <你的 unitree_ros2 路径>/cyclonedds_ws/install/setup.bash
cd ~/go2slam
colcon build --symlink-install
```

*(以下所有终端操作前均需加载宇树 DDS 环境与本工作空间：`source ~/go2slam/install/setup.bash`)*

### 2. 启动 2D 建图与保存地图
```bash
# 终端 1：启动建图（建议使用实体遥控器以 ≤0.3m/s 慢速建图）
ros2 launch go2_core go2_start.launch.py use_slamtoolbox:=true

# 终端 2：建图满意后保存地图（先不要关闭终端 1）
mkdir -p ~/go2slam/maps
ros2 run nav2_map_server map_saver_cli -f ~/go2slam/maps/go2_map --ros-args -p save_map_timeout:=10.0
```

### 3. 启动 Nav2 自主导航
> ⚠️ **真机安全提醒**：首次或更换地图后，请先使用 `enable_twist_bridge:=false` 在 RViz2 中确认 `2D Pose Estimate` 激光对齐、代价地图与规划路径正常；接通实机控制时务必保持实体遥控器在手、随时可接管或急停。

```bash
# ① 安全空载模式（默认断开控制桥接，机器狗不会移动）
ros2 launch go2_navigation2 go2_nav2.launch.py enable_twist_bridge:=false

# ② 真机导航模式（接通控制桥接，启动后先在 RViz2 点 2D Pose Estimate 再点 Nav2 Goal）
ros2 launch go2_navigation2 go2_nav2.launch.py enable_twist_bridge:=true
```

---

## 🙏 鸣谢

本项目在开源仓库 [FishPlusDragon/unitree-go2-slam-toolbox](https://github.com/FishPlusDragon/unitree-go2-slam-toolbox) 的基础上进行了工程清理、驱动完善、纯 2D Nav2 全栈补齐与真机安全调优，感谢原作者的开源贡献！
