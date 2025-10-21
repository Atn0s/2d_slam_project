# 2D SLAM 项目

基于 ROS 2 Humble 的差分驱动小车自主导航与 SLAM 系统

---

## 📋 目录

- [系统概述](#系统概述)
- [硬件配置](#硬件配置)
- [软件架构](#软件架构)
- [快速开始](#快速开始)
- [使用指南](#使用指南)
- [功能模块](#功能模块)
- [故障排除](#故障排除)
- [开发计划](#开发计划)
- [贡献指南](#贡献指南)
- [许可证](#许可证)

---

## 🎯 系统概述

本项目实现了一个完整的 2D SLAM 和自主导航系统，适用于差分驱动机器人在迷宫等结构化环境中的探索和导航。

### 核心特性

- ✅ **实时 SLAM**：基于 SLAM Toolbox 的 2D 建图
- ✅ **激光里程计**：RF2O 激光扫描匹配
- ✅ **自主导航**：Nav2 导航栈
- ✅ **路点导航**：预定义路径顺序导航
- ✅ **智能脱困**：自定义恢复行为插件
- ✅ **离散速度控制**：适配低成本驱动器

---

## 🛠️ 硬件配置

### 主要组件

| 组件 | 型号/规格 | 说明 |
|------|----------|------|
| **激光雷达** | RPLIDAR C1 | 360° 扫描，16m 量程 |
| **底盘** | 差分驱动 | 轮距约 0.22m，直径约 0.22m |
| **通信** | 蓝牙串口 | 2 个模块（雷达 + 电机控制）|
| **计算平台** | x86_64 Linux | ROS 2 Humble |

### 蓝牙设备地址

```bash
# 雷达模块
04:25:01:20:02:8D

# 电机控制模块
04:25:01:20:02:93
```

---

## 🏗️ 软件架构

### 包结构

```
robot2_ws/
├── src/
│   ├── robot2_bringup/          # 启动文件和配置
│   │   ├── config/              # Nav2 参数配置
│   │   ├── launch/              # 启动文件
│   │   └── maps/                # 地图文件
│   ├── robot2_imu_serial/       # 速度控制节点
│   ├── behavior_ext_plugins/    # 自定义行为插件
│   ├── goal_oriented_explorer/  # 路点导航节点
│   └── rplidar_ros/             # RPLIDAR 驱动
├── build/                       # 编译输出
├── install/                     # 安装文件
└── log/                         # 日志文件
```

### 节点架构

```mermaid
graph TD
    A[RPLIDAR C1] -->|/scan| B[rf2o_laser_odometry]
    B -->|/odom_rf2o| C[SLAM Toolbox]
    C -->|/map| D[Nav2 Stack]
    D -->|/cmd_vel| E[Velocity Scaler]
    E -->|串口| F[电机驱动器]
    G[Waypoint Navigator] -->|/goal_pose| D
```

---

## 🚀 快速开始

### 环境要求

- **操作系统**：Ubuntu 22.04
- **ROS 版本**：ROS 2 Humble
- **Python**：3.10+
- **依赖**：Nav2, SLAM Toolbox, RF2O

### 安装步骤

```bash
# 1. 克隆仓库
cd ~
git clone https://github.com/Atn0s/2d_slam_project.git
cd 2d_slam_project/robot2_ws

# 2. 安装依赖
sudo apt update
sudo apt install -y \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    python3-serial

# 3. 编译工作空间
colcon build --symlink-install

# 4. 加载环境
source install/setup.bash
```

---

## 📖 使用指南

### 🔧 启动前准备

#### 1. 配置蓝牙串口（每次开机执行一次）

```bash
sudo rfcomm bind 0 04:25:01:20:02:8D 1  # 雷达模块
sudo rfcomm bind 1 04:25:01:20:02:93 1  # 电机控制模块
```

**说明**：配置后在关机前会一直保存，只需执行一次。

---

### 🎬 启动流程（必须按顺序）

所有终端打开后，先执行：
```bash
source install/setup.bash
```

#### **终端 1：启动激光雷达**

```bash
ros2 launch rplidar_ros view_rplidar_c1_launch.py
```

**预期输出**：
```
[rplidar_node-1] [INFO] RPLidar S/N: 7C8BE195C1E79ED8B5E29EF1F85C4A7D
[rplidar_node-1] [INFO] Firmware Ver: 1.02
[rplidar_node-1] [INFO] Hardware Rev: 18
[rplidar_node-1] [INFO] RPLidar health status : OK.
[rplidar_node-1] [INFO] Start
[rplidar_node-1] [INFO] current scan mode: Standard, sample rate: 5 Khz
```

**检查**：在 RViz 中应该看到闪烁的激光点云。

⚠️ **故障处理**：如果没有点云，按 `Ctrl+C` 关闭并重启终端，或重启小车（蓝牙连接超时）。

---

#### **终端 2：启动 SLAM**

```bash
ros2 launch robot2_bringup maze_slam_no_ekf.launch.py
```

**预期输出**：
```
[rf2o_laser_odometry_node-3] [INFO] [rf2o] execution time (ms): 12.937223
[rf2o_laser_odometry_node-3] [INFO] [rf2o] LASERodom = [0.711193 -3.505015 3.035253]
[rf2o_laser_odometry_node-3] [INFO] BASEodom = [0.760910 -3.510322 -0.106340]
```

**说明**：这一步一般不会有问题。

---

#### **终端 3：启动导航栈**

```bash
ros2 launch robot2_bringup navigation_only.launch.py
```

**预期输出**（最后出现蓝色文本）：
```
[lifecycle_manager-8] [INFO] [lifecycle_manager_navigation]: Managed nodes are active
[lifecycle_manager-8] [INFO] [lifecycle_manager_navigation]: Creating bond timer...
```

⚠️ **故障处理**：如果有错误，按 `Ctrl+C` 重开终端。

---

#### **终端 4：启动速度控制节点**

```bash
ros2 run robot2_imu_serial scaled_velocity_node
```

**预期输出**：
```
[INFO] [scaled_velocity_node]: 速度控制串口已打开: /dev/rfcomm0 @ 115200 baud
```

**说明**：这一步一般不会有问题。

---

#### **终端 5：启动可视化（RViz）**

```bash
ros2 launch nav2_bringup rviz_launch.py
```

**检查**：应该能够清晰看到 SLAM 界面和地图。

---

#### **终端 6：启动路点导航**

```bash
ros2 run goal_oriented_explorer waypoint_navigator
```

**预期输出**：
```
🚀 Waypoint Navigator Initialized
📍 Total waypoints: 10
🎯 Navigating to Waypoint 1/10: (0.00, 0.00)
✅ Goal accepted, navigating...
```

✅ **完成**：小车应该开始自动导航！

---

## 🧩 功能模块

### 1️⃣ SLAM 建图

- **算法**：SLAM Toolbox（同步模式）
- **里程计**：RF2O 激光扫描匹配
- **地图分辨率**：0.05m
- **更新频率**：5 Hz

### 2️⃣ 自主导航

- **全局规划器**：NavFn（Dijkstra）
- **局部规划器**：Regulated Pure Pursuit（RPP）
- **恢复行为**：
  - 标准旋转（Spin）
  - 智能后退（BackUpTwzFree）
  - 等待（Wait）

### 3️⃣ 路点导航

预定义路点序列：

| 序号 | 坐标 (x, y) | 说明 |
|------|-------------|------|
| 1 | (0.0, 0.0) | 起点 |
| 2 | (0.7, 0.0) | 向右 |
| 3 | (0.7, -0.7) | 向下 |
| 4 | (1.4, -0.7) | 向右 |
| 5 | (1.4, 0.0) | 向上 |
| 6 | (2.1, 0.0) | 向右 |
| 7 | (2.1, -1.4) | 向下 |
| 8 | (1.4, -1.4) | 向左 |
| 9 | (1.4, -2.1) | 向下 |
| 10 | (2.1, -2.1) | 终点 |

**总距离**：约 6.3m

---

## 🐛 故障排除

### 问题 1：雷达无点云

**症状**：RViz 中看不到激光点云

**解决**：
```bash
# 1. 检查蓝牙连接
ls /dev/rfcomm*  # 应该看到 rfcomm0 和 rfcomm1

# 2. 重新绑定蓝牙
sudo rfcomm unbind 0
sudo rfcomm bind 0 04:25:01:20:02:8D 1

# 3. 重启雷达节点
# 按 Ctrl+C 关闭，然后重新启动
```

---

### 问题 2：导航失败

**症状**：机器人不移动或频繁恢复

**解决**：
```bash
# 1. 检查代价地图
ros2 topic echo /local_costmap/costmap_raw --once

# 2. 检查速度命令
ros2 topic echo /cmd_vel

# 3. 检查串口
ls -l /dev/rfcomm1  # 应该有读写权限
```

---

### 问题 3：SLAM 漂移

**症状**：地图扭曲或重叠

**解决**：
- 降低机器人速度
- 增加扫描匹配分辨率（在 `slam_toolbox_params.yaml` 中）
- 确保雷达安装牢固

---

## 🗺️ 开发计划

- [ ] 添加 IMU 融合（EKF）
- [ ] 实现自主探索算法
- [ ] 添加动态障碍物检测
- [ ] 优化窄道导航性能
- [ ] 添加 Web 控制界面

---

## 🤝 贡献指南

欢迎贡献代码、报告问题或提出改进建议！

1. Fork 本仓库
2. 创建特性分支 (`git checkout -b feature/AmazingFeature`)
3. 提交更改 (`git commit -m 'Add some AmazingFeature'`)
4. 推送到分支 (`git push origin feature/AmazingFeature`)
5. 开启 Pull Request

---

## 📄 许可证

本项目采用 Apache 2.0 许可证 - 详见 [LICENSE](LICENSE) 文件

---

## 📧 联系方式

- **项目维护者**：Atn0s
- **项目地址**：https://github.com/Atn0s/2d_slam_project

---

## 🙏 致谢

- [ROS 2 Navigation](https://navigation.ros.org/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [RF2O Laser Odometry](https://github.com/MAPIRlab/rf2o_laser_odometry)
- [RPLIDAR ROS](https://github.com/Slamtec/rplidar_ros)

---

**最后更新**：2025-01-21