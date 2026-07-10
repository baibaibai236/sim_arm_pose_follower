# Arm Pose Follower — 深度相机人体手臂 → UR5 仿真跟随

深度相机（Astra Pro）实时检测人体右臂姿态，通过几何映射驱动 CoppeliaSim 中的 UR5 机械臂同步跟随。

## 系统架构

```
┌──────────────┐    RGB + Depth     ┌─────────────────┐    ArmVectors     ┌───────────────┐   JointState   ┌────────────────────┐
│  Astra Pro   │ ─────────────────→ │ pose_detector.py │ ────────────────→ │ arm_mapper.py │ ──────────────→ │ CoppeliaSim (UR5)  │
│  深度相机     │                    │  YOLOv8-pose     │                   │ 坐标变换+几何  │                │ ur5_ros_control.lua│
└──────────────┘                    └─────────────────┘                   └───────────────┘                └────────────────────┘
```

### 数据流

1. **Astra Pro 深度相机** 发布 RGB (`/usb_cam/image_raw`) 和深度图 (`/camera/depth/image_raw`)
2. **pose_detector.py** — 用 YOLOv8-pose 检测右臂关键点（肩 5、肘 7、腕 9），结合深度图反投影到相机坐标系 3D 坐标，发布 `ArmVectors` 消息到 `/arm_vectors`
3. **arm_mapper.py** — 将相机坐标系下的手臂向量变换到 UR5 基座坐标系，用几何方法计算前 3 个关节角（基座旋转、肩部抬升、肘部弯曲），发布 `JointState` 到 `/arm_pose/joint_angles`
4. **ur5_ros_control.lua** — CoppeliaSim 场景脚本，订阅 `/arm_pose/joint_angles`，驱动 UR5 仿真模型实时跟随

## 目录结构

```
arm_pose_follower/
├── README.md
├── .gitignore
├── CMakeLists.txt              # ROS catkin 编译配置
├── package.xml                 # ROS 包清单
├── msg/
│   └── ArmVectors.msg          # 自定义消息：肩/肘/腕 3D 坐标 + 手臂向量
├── scripts/
│   ├── pose_detector.py        # YOLOv8-pose 姿态检测节点
│   ├── arm_mapper.py           # 3D 坐标 → UR5 关节角映射节点
│   └── yolov8n-pose.pt         # YOLOv8 姿态检测模型权重 (~13 MB)
└── coppeliasim/
    └── ur5_ros_control.lua     # 非沉浸式 Lua 脚本（订阅 joint_angles，驱动 UR5）
```

## 依赖

### 系统环境

- Ubuntu 20.04
- ROS Noetic
- Python 3.8+
- [CoppeliaSim Edu V4.1.0](https://www.coppeliarobotics.com/downloads)（需 ROS 插件）

### Python 包

```
pip install ultralytics opencv-python numpy rospkg
```

### ROS 包

```
sudo apt install ros-noetic-cv-bridge ros-noetic-message-filters
```

### 硬件

- Orbbec Astra Pro 深度相机（ROS 驱动：`ros-astra-camera`）

## 使用方法

### 1. 编译 ROS 包

```bash
cd ~/ros_ws                    # 或你的 catkin workspace
ln -s /path/to/arm_pose_follower src/arm_pose_follower
catkin_make
source devel/setup.bash
```

### 2. 下载模型权重

如果 git 仓库不包含模型文件，手动下载：

```bash
# 在 arm_pose_follower/scripts/ 目录下
wget https://github.com/ultralytics/assets/releases/download/v0.0.0/yolov8n-pose.pt
```

### 3. 启动相机

```bash
roslaunch astra_camera astrapro.launch
```

### 4. 启动 USB 摄像头（RGB）

```bash
rosrun usb_cam usb_cam_node
```

### 5. 启动姿态检测

```bash
rosrun arm_pose_follower pose_detector.py
```

### 6. 启动关节映射

```bash
rosrun arm_pose_follower arm_mapper.py
```

### 7. 启动 CoppeliaSim 仿真

```bash
source /opt/ros/noetic/setup.bash
cd ~/CoppeliaSim_Edu_V4_1_0_Ubuntu20_04
LD_LIBRARY_PATH=.:/opt/ros/noetic/lib ./coppeliaSim
```

**场景搭建步骤**（首次使用）：

1. 拖入 UR5 模型：`Models → robots → non-mobile → UR5.ttm`
2. 右键 UR5 → `Add → Associated child script → Non-threaded`
3. 双击脚本图标，将 `coppeliasim/ur5_ros_control.lua` 的全部内容粘贴进去
4. `File → Save scene` 保存场景
5. 点 ▶️ 启动仿真，UR5 将跟随你的右臂运动

## 关键技术点

### 坐标系变换

相机坐标系 (X=右, Y=下, Z=前) → UR5 基座坐标系 (X=前, Y=左, Z=上)：

```
[x_ur5]   [ 0  0  1] [x_cam]
[y_ur5] = [-1  0  0] [y_cam]
[z_ur5]   [ 0 -1  0] [z_cam]
```

### 关节角计算（逆运动学简化）

用几何方法而非数值 IK：

- **Joint 1**（基座旋转）：上臂在 XY 平面的方位角 `atan2(vy, vx)`
- **Joint 2**（肩部抬升）：上臂与水平面夹角，减去 π/2 适配 UR5 零位（竖直向上）
- **Joint 3**（肘部弯曲）：上臂与前臂的点积 → 夹角

### CoppeliaSim ROS 回调陷阱

- `simROS.subscribe` 的回调运行在 ROS 订阅线程，**不能直接调 `sim.setJointTargetPosition`**（非线程安全）
- 解法：回调中只保存数据到缓存表，`sysCall_actuation()` 在主仿真线程中读取并执行

## 作者

哈工大未来技术学院 · 机器人工程

## 许可

MIT License
