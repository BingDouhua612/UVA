# UAV Cargo Delivery Mission (E-task)

## 项目概述

本项目实现了一套**基于 FAST-LIO2 激光雷达 SLAM + PX4 飞控**的无人机自主货物投递任务系统。无人机搭载 **Livox MID-360** 激光雷达，在无 GPS 环境下完全依赖 LiDAR SLAM 进行定位和导航，自动执行"起飞 → 巡航 → 货物投放 → 降落"的全流程任务。

---

## 系统架构

```
┌─────────────────────────────────────────────────────────────────────────┐
│                         ROS 1 / Noetic                                  │
│                                                                         │
│   ┌──────────────────┐     ┌──────────────────┐                        │
│   │  Livox MID-360   │────>│   FAST-LIO2      │                        │
│   │  LiDAR Driver    │     │   SLAM Node      │                        │
│   └──────────────────┘     └────────┬─────────┘                        │
│                                     │ /Odometry (nav_msgs/Odometry)    │
│                                     ▼                                   │
│                            ┌──────────────────┐                        │
│                            │   odom_adapter   │  (新增)                 │
│                            │  FAST-LIO2→MAVROS│                        │
│                            └────────┬─────────┘                        │
│                                     │ /mavros/vision_pose/pose         │
│                                     ▼                                   │
│   ┌──────────────────┐     ┌──────────────────┐                        │
│   │     PX4 FCU      │<───>│     MAVROS       │                        │
│   │  (EKF2 + Vision) │     │  (ROS-MAVLink)   │                        │
│   └──────────────────┘     └────────┬─────────┘                        │
│                                     │ /mavros/setpoint_raw/local       │
│                                     │ /mavros/state                    │
│                                     ▼                                   │
│                            ┌──────────────────┐                        │
│                            │ Mission Manager  │                        │
│                            │  (FSM控制器)      │                        │
│                            └──────────────────┘                        │
│                                     │                                   │
│                            ┌──────────────────┐                        │
│                            │  PathFollower    │  (新增)                 │
│                            │  (轨迹跟踪器)     │                        │
│                            └──────────────────┘                        │
└─────────────────────────────────────────────────────────────────────────┘
```

### 核心节点说明

| 节点 | 包/来源 | 功能 |
|------|---------|------|
| `livox_ros_driver2` | 第三方 | Livox MID-360 激光雷达驱动，发布原始点云 |
| `laserMapping` | `fast_lio` | FAST-LIO2 SLAM，发布 `/Odometry` (nav_msgs/Odometry) |
| **`odom_adapter`** | 本项目 **新增** | 将 `/Odometry` 桥接为 `/mavros/vision_pose/pose` 供 PX4 视觉融合 |
| `mavros` | 第三方 | PX4 与 ROS 通信桥梁 |
| `mission_manager` | 本项目已有 **改造** | 有限状态机控制器，调用 PathFollower 执行轨迹跟踪 |
| **`PathFollower`** | 本项目 **新增** | 基于速度控制的轨迹跟踪算法（pure pursuit + 制导律） |

---

## 文件结构

```
uav_mission_ctrl/
├── CMakeLists.txt
├── config/
│   └── waypoints.yaml              # 航点配置文件（YAML格式）
├── include/uav_mission_ctrl/
│   ├── mission_manager.h           # FSM控制器头文件
│   └── path_follower.h             # 路径跟踪器头文件 (新增)
├── launch/
│   └── mission_mid360.launch       # 一键启动launch文件 (重写)
└── src/
    ├── mission_manager.cpp         # FSM控制器实现
    ├── path_follower.cpp           # 路径跟踪器实现 (新增)
    └── odom_adapter.cpp            # FAST-LIO2→MAVROS桥接 (新增)
```

---

## 关键模块设计

### 1. odom_adapter （新增）

**作用**：打通 FAST-LIO2 SLAM 与 PX4 EKF 之间的数据链路。

**数据流**：
```
/Odometry                  /mavros/vision_pose/pose         PX4 EKF2
(nav_msgs/Odometry)  ──>  (PoseStamped)                ──> 视觉位置+偏航融合
                    ──>  /mavros/vision_pose/odom_covariance
                         (PoseWithCovarianceStamped)   ──> 协方差信息
```

**关键参数**（可在 launch 文件中修改）：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `input_odom_topic` | `/Odometry` | FAST-LIO2 发布的里程计话题 |
| `output_pose_topic` | `/mavros/vision_pose/pose` | 发送给 PX4 的位姿话题 |
| `frame_id` | `map` | 坐标系名称 |
| `pub_rate` | 50.0 Hz | 发布频率 |

### 2. PathFollower （新增）

**作用**：给定一串航点（waypoints），输出平滑的速度指令让无人机沿轨迹飞行。

**控制原理**：
- PX4 在 **OFFBOARD** 模式下接受 `/mavros/setpoint_raw/local` 速度指令
- PathFollower 采用 **纯跟踪 (Pure Pursuit) + 制导律** 算法：
  1. 计算当前位置与目标航点的横向偏差
  2. 根据偏差生成加速度指令（比例控制）
  3. 限制最大速度和加速度，输出平滑速度
- 到达最后一站后自动过渡到下一 FSM 状态

**航点格式**（`config/waypoints.yaml`）：

```yaml
waypoints:
  - id: 1
    x: 2.0
    y: 0.0
    z: 0.8
    delay: 0.0        # 到达后停留时间（秒）
    action: "flyover"  # flyover=飞越, drop=投放, land=降落

  - id: 2
    x: 2.0
    y: 3.0
    z: 0.8
    delay: 2.0
    action: "flyover"

  - id: 3
    x: -2.0
    y: 3.0
    z: 0.8
    delay: 0.0
    action: "drop"     # 到达后触发货物投放

  - id: 4
    x: 0.0
    y: 0.0
    z: 0.8
    delay: 0.0
    action: "land"     # 到达后降落
```

### 3. Mission Manager （改造）

增加了 CRUISE 状态的实现——原先的 CRUISE 是空的占位，现在调用 `PathFollower` 执行轨迹跟踪。

**FSM 状态机**：

```
IDLE → TAKEOFF → HOVER_READY → CRUISE → DROP → LAND
  ↑                                            │
  └────────────────────────────────────────────┘
```

- **IDLE**：等待 odometry + 自检 → 等待 OFFBOARD 模式+Armed
- **TAKEOFF**：垂直起飞到安全高度
- **HOVER_READY**：悬停等待启动信号
- **CRUISE**：**PathFollower 航点跟踪**（实际飞行阶段）
- **DROP**：到达投放点，执行货物释放
- **LAND**：降落

### 4. launch 文件 （重写）

`launch/mission_mid360.launch` — 一键启动整个系统。

**启动顺序**（带延迟保证时序）：

```
① Livox MID-360 驱动
② FAST-LIO2 SLAM
③ odom_adapter          ← 立即桥接视觉位姿到 PX4
④ MAVROS                ← PX4 开始接收 vision_pose
⑤ mission_manager       ← 延迟 3 秒启动（等 MAVROS 稳定）
⑥ RViz                  ← 可视化（可选）
```

---

## PX4 参数配置

使用前必须在 QGroundControl 中设置以下 PX4 参数：

| 参数 | 值 | 说明 |
|------|-----|------|
| `EKF2_AID_MASK` | 245 | 启用 GPS + 视觉位置 + 视觉偏航 |
| `EKF2_HGT_MODE` | Vision | 使用视觉高度 |
| `EKF2_EV_CTRL` | 7 | 融合外部视觉位置和偏航 |
| `EKF2_EV_DELAY` | 0.0 | 视觉数据延迟补偿（根据实际调整） |
| `SYS_HITL_EN` | 0 | 关闭 HITL |

---

## 使用流程

### 硬件准备
- 无人机搭载 **PX4 飞控**（Pixhawk 系列）
- 安装 **Livox MID-360** 激光雷达
- 机载计算机（如 Jetson Orin / Raspberry Pi 5）通过 USB 连接飞控

### 一键启动

```bash
# 在机载计算机上
roslaunch uav_mission_ctrl mission_mid360.launch
```

### 手动飞行

1. 启动 launch 文件
2. 等待约 5 秒，确认终端显示：
   - `[odom_adapter] Published pose: (x, y, z)`
   - `[MissionManager] Waiting for odometry ... → Waiting for mission_start signal`
3. 通过 **RC 遥控器** 或 **QGroundControl**：
   - ① 解锁（Arm）
   - ② 切换到 OFFBOARD 模式
4. FSM 自动执行全流程任务

---

## 使用到的 ROS 消息类型

### 订阅
| 话题 | 类型 | 说明 |
|------|------|------|t

| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO2 里程计 |
| `/mavros/state` | `mavros_msgs/State` | PX4 状态（Armed、模式） |
| `/mavros/local_position/odom` | `nav_msgs/Odometry` | （备用）PX4 自身里程计 |
| `/mission_start` | `std_msgs/Bool` | 外部启动信号 |

### 发布
| 话题 | 类型 | 说明 |
|------|------|------|
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 速度位置控制指令 |
| `/mavros/cmd/arming` | `mavros_msgs/CommandBool` | 解锁/锁定指令 |
| `/mavros/set_mode` | `mavros_msgs/SetMode` | 模式切换指令 |
| `/mission_status` | `std_msgs/String` | 当前状态（调试用） |

---

## 修改指南

### 修改航点
编辑 `config/waypoints.yaml`，按需增删航点。不需重新编译。

### 修改飞行参数
在 `launch/mission_mid360.launch` 的 `mission_manager` 节点参数区调整：

```xml
<param name="takeoff_altitude"  type="double" value="0.8" />   <!-- 起飞高度 -->
<param name="hover_duration"    type="double" value="3.0" />   <!-- 悬停时间 -->
<param name="waypoint_radius"   type="double" value="0.3" />   <!-- 到达判定半径 -->
<param name="control_rate"      type="double" value="20.0" />  <!-- 控制频率 -->
```

### 修改导航参数
在 `path_follower.h` 中调整控制参数：

```cpp
double k_att_ = 2.0;            // 位置比例增益
double k_v_   = 3.0;            // 速度比例增益
double max_vel_ = 1.5;          // 最大速度 (m/s)
double max_acc_ = 2.0;          // 最大加速度 (m/s²)
double yaw_kp_ = 1.0;           // 偏航比例增益
```

### 切换 SLAM 算法
如需更换为其他 SLAM（如 Cartographer、LIO-SAM）：
1. 确保新 SLAM 发布 `nav_msgs/Odometry`
2. 在 launch 文件中调整 `input_odom_topic` 参数
3. 无需修改任何代码

---

## 编译

```bash
cd ~/uav_ws
catkin build uav_mission_ctrl
source devel/setup.bash