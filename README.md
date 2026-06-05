# 第二十八届中国机器人及人工智能大赛"空地协同赛道" (无人机端)

本仓库包含 **第二十八届中国机器人及人工智能大赛"空地协同赛道"** 比赛所用的 **FS-J310无人机** 端完整代码及工程文件。

项目集成自主与协同飞行功能，核心技术栈涵盖 **Faster-LIO 激光SLAM定位**、**Ego-Planner 局部路径规划**、**YOLOE 目标检测** 以及 **行为树 (Behavior Tree) 任务决策**。

![系统架构图](system_architecture.png)

---

## 1. 快速开始

> ⚠️ 本项目必须放置在 `/home/nvidia/` 用户根目录下，脚本和配置均依赖此固定路径。
>
> 配置步骤**每架飞机只需执行一次**，后续使用只需执行 [1.2 运行与停止](#12-运行与停止) 即可。

### 1.1 首次部署

**① 赋予文件权限**

```bash
sudo chmod 777 -R ~/28com_uav/
```

**② 安装依赖**

```bash
pip3 install --upgrade certifi "huggingface_hub<0.27" -i https://pypi.tuna.tsinghua.edu.cn/simple --trusted-host pypi.tuna.tsinghua.edu.cn
```

**③ 编译代码**

```bash
bash ~/28com_uav/shfiles/build.sh
```

> 脚本使用 `catkin_make` 增量编译，仅重新编译有改动的包。首次编译约需 5-10 分钟，之后增量编译很快。

**④ 雷达 & 相机一键配置**

> 脚本将自动完成：
>
> 1. 配置 Livox MID360 雷达连接参数
> 2. 读取 D435i 相机内参并保存到 `config/d435i_camera.yaml`
> 3. 将相机参数同步到 ego-planner 的 launch 文件

```bash
bash ~/28com_uav/shfiles/configure.sh
```

> ⚠️ 运行前请确保：已给雷达供电，雷达网卡 IP 已配置为 `192.168.1.50`，D435i 已通过 USB 连接。

### 1.2 运行与停止

**启动**

> 启动前请确保已按照 [操作文档](doc/操作文档.md) 完成所有飞行前准备工作（场地搭建、刺针安装、遥控器检查、无人机配置等）。

一键启动所有模块（传感器、定位、规划、检测、任务决策）：

```bash
# 完整比赛流程
bash ~/28com_uav/shfiles/start.sh

# 打气球单项测试
bash ~/28com_uav/shfiles/hit_balloon.sh
```

启动后会自动打开多个终端窗口，按顺序依次拉起以下节点：

| 顺序 | 节点                  | 说明                        |
| :--: | --------------------- | --------------------------- |
|  1  | `realsense2_camera` | D435i 相机驱动 (RGB + 深度) |
|  2  | `usb_cam`           | 下视单目相机 (二维码识别)   |
|  3  | `livox_ros_driver2` | MID360 雷达驱动             |
|  4  | `mavros`            | 飞控通信桥接                |
|  5  | `faster_lio`        | 激光SLAM定位                |
|  6  | `ego_planner`       | 局部路径规划                |
|  7  | `object_det`        | YOLOE 目标检测              |
|  8  | `mission_pkg`       | 行为树任务决策              |

> 运行日志自动保存到 `~/28com_uav/logs/<时间戳>/` 目录。

**停止**

```bash
bash ~/28com_uav/shfiles/kill_ros_python.sh
```

> 脚本会依次：优雅关闭 ROS 节点 → 强制清理残留 ROS 进程 → 强制清理残留 Python 进程。

---

## 2. 核心系统功能

### 2.1 传感器层 (Sensors)

- **Intel RealSense D435i**:
  - **RGB图**: 用于 `object_det` 节点识别方框和气球。
  - **深度图**: 用于 `ego-planner` 的 **建图模块** 构建局部深度地图。
- **下视单目相机**: 用于 `mission_pkg` 的 **二维码检测**。
- **Mid360 雷达 & IMU**: 提供点云和惯性数据，用于 `faster-lio` 进行高精度定位。

### 2.2 雷达定位 (Localization)

- **模块**: `faster-lio (src/faster-lio-main)`
- **功能**: 接收 Mid360 雷达点云与 IMU 数据，输出高频、高精度的无人机位姿 (Pose)。
- **数据流**: 雷达/IMU → Faster-LIO → MAVROS → PX4 飞控 (作为 EKF2 融合源)。
- **注意**: `mission_pkg` 和 `ego-planner` 使用的位姿来自 **飞控 EKF2 融合后** 的输出 (通过 MAVROS 回传)，而非直接使用 Faster-LIO 的原始输出。

### 2.3 路径规划 (Planning)

- **模块**: `ego-planner (src/ego-planner)`
- **功能**: 在复杂环境中进行实时避障规划。
- **输入**:
  - 深度图 (来自 D435i)。
  - 目标点 (来自 `mission_pkg` 的 `planning_control` 动作指令)。
- **输出**: 平滑且无碰撞的飞行轨迹 (Trajectory)，发送给控制层执行。

### 2.4 目标检测 (Perception)

- **模块**: `object_det (src/object_det)`
- **算法**: YOLOE (基于 PyTorch/Ultralytics)
- **输入**: D435i 的 RGB 图像。
- **输出**: 目标的边界框 (Bounding Box) 及 4 个角点的像素坐标。
- **作用**: 数据发送给 `mission_pkg` 中的感知层动作节点，用于：
  - **目标定位**: 解算目标的三维空间坐标。
  - **目标跟踪**: 实时反馈目标在图像中的像素偏差。

### 2.5 任务决策 (Core Decision Making)

- **模块**: `mission_pkg (src/mission_pkg)`
- **核心逻辑**: 基于 **行为树 (BehaviorTree.CPP)** 构建的任务调度系统。
- **动作节点拆解**:
  - **感知动作 (Perception)**:
    - `TargetTracker`: 持续跟踪红气球/方框，输出实时像素坐标。
    - `TargetLocator`: 将 2D 检测结果转换为 3D 世界坐标。
    - `ArucoDetector`: 识别地面 ArUco 二维码 ID。
  - **控制动作 (Control Actions)**:
    - `Takeoff / Land`: 起飞与降落控制。
    - `GoTo`: 发送简单的位置设定点。
    - `PlanningControl`: 调用 Ego-Planner 生成并跟踪轨迹飞向目标点。
    - `VisualServo`: 视觉伺服控制，根据像素偏差直接调整无人机姿态与位置，用于撞击气球等精细操作。
- **输出**: 最终封装好的控制指令通过 MAVROS 发送给飞控。

### 2.6 通信与控制 (Communication)

- **MAVROS**: 作为机载电脑 (NX) 与飞行控制器 (PX4) 之间的通信桥梁，负责双向数据转发。

### 2.7 空地协同通信 (UDP Bridge)

- **模块**: `udp_bridge (src/udp_bridge)`
- **功能**: 通过 UDP 协议在无人机与无人车之间**双向传输定位数据**，实现空地坐标共享。
- **数据流**:
  - **发送**: 订阅本机 MAVROS 里程计，以 30Hz 发送给对方设备。
  - **接收**: 接收对方 UDP 数据包，发布为 ROS 话题供其他节点使用。
- **发布话题**:
  - `/udp_bridge/peer_odom` (`nav_msgs/Odometry`): 对方完整里程计 (位置+姿态+速度)。
  - `/udp_bridge/peer_pose` (`geometry_msgs/PoseStamped`): 对方轻量位姿。
- **可配置参数**: `peer_ip` (对方 IP)、`local_port` / `peer_port` (收发端口)、`send_rate` (发送频率)。

> 💡 用户可基于双方坐标信息，自行开发**空地协同撞击无人车气球**的策略（利用坐标计算相对位置直接规划航点），而无需依赖视觉伺服方式。

---

## 3. 目录结构说明

```
28com_uav/
├── src/
│   ├── faster-lio-main/      # 激光SLAM定位算法
│   ├── ego-planner/          # 局部路径规划算法
│   ├── object_det/           # YOLOE 目标检测
│   ├── mission_pkg/          # 核心任务包 (行为树实现)
│   ├── udp_bridge/           # 空地协同 UDP 通信桥接
│   ├── livox_ros_driver2/    # Mid360 雷达驱动
│   ├── realsense-ros-2.3.2/  # D435i 相机 ROS 驱动
│   ├── behaviortree_cpp/     # 行为树库
│   ├── cv_bridge/            # OpenCV-ROS 桥接
│   └── common_msgs/          # 自定义 ROS 消息
├── shfiles/                  # 启动与辅助脚本
│   ├── build.sh              # 增量编译脚本
│   ├── configure.sh          # 雷达 & 相机一键配置
│   ├── start.sh              # 一键启动 (完整比赛)
│   ├── hit_balloon.sh        # 一键启动 (打气球测试)
│   ├── test_detection.sh     # 检测模块测试
│   ├── kill_ros_python.sh    # 进程清理脚本
│   └── read_d435i_intrinsics.py  # D435i 内参读取工具
├── config/                   # 配置文件
│   └── d435i_camera.yaml     # D435i 相机参数
├── logs/                     # 运行日志 (自动生成)
├── doc/                      # 项目文档
└── README.md
```
