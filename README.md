# amphibious_ugv — 水陆两栖履带无人车仿真平台

基于 **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8)** 的水陆两栖履带无人车全栈仿真工程。

平台以 `OzBot ATR` 履带底盘为基础，进行了参数化尺寸与惯量建模、密封下船体与尾部双推进器改装，装配 360° 多传感器套件（8 路环视 RGB 相机、2 路前后 RGB-D 深度相机、128 线三维激光雷达、IMU 与 GNSS），实现了自定义 Gazebo 水动力浮力/阻尼与动态履带链板插件、GNSS/IMU 融合里程计、岸坡自适应激光点云地面滤波、RGB-D 锥桶与河面浮木检测避障、`slam_toolbox` 在线建图、Nav2 水陆跨域自主导航，以及视觉闭合标线自主巡线。

## 演示视频

- 水陆跨域连续任务（泥地越野 → 断桥下水绕行漂浮原木 → 城区锥桶视觉避障）：[videos/城市侦察_完整运行.mp4](videos/城市侦察_完整运行.mp4)
- 城区闭合标线巡线（单目黄线跟踪与自动回圈停车）：[videos/城区巡线返回.mp4](videos/城区巡线返回.mp4)

---

## 系统分层架构

### 1. ROS 2 六层功能包结构

工程按职责拆分为六个独立功能包，底层模型、仿真插件、运动控制、环境感知、导航调度与顶层启动相互解耦，并通过 `control_manager`、`perception_manager` 与 `mission_manager` 统一管理运行状态与话题仲裁：

```text
amphibious_ugv/
├── src/
│   ├── amphibious_description/          # [第 1 层] 整车与传感器建模层
│   │   ├── config/vehicle.yaml          # 车体/履带几何尺寸、质量、缩放比例与吃水参数
│   │   ├── meshes/                      # 底盘 DAE 网格、履带 STL 与密封下船体网格
│   │   ├── urdf/amphibious.urdf.xacro   # 参数化车体、双侧履带、36 片链板、尾导管推进器与惯量宏
│   │   ├── urdf/sensors.xacro           # 车顶环视顶架、8×单目RGB、2×宽幅双目RGB-D、128线雷达、IMU与GNSS
│   │   └── launch/display.launch.py     # 独立加载 URDF/TF 树并在 RViz2 检查模型
│   │
│   ├── amphibious_gazebo/               # [第 2 层] 物理仿真插件与桥接层
│   │   ├── src/water_system.cpp         # 10×6×6 体素排水浮力、水动力阻尼与双推进器施力插件
│   │   ├── src/floating_body_system.cpp # 1440 微元圆柱浮力插件（河道漂浮原木）
│   │   ├── src/track_visual_system.cpp  # 双侧 36 片履带链板循环运动与负重轮辐条滚动插件
│   │   ├── src/cinema_camera_system.cpp # 多机位跟拍、侧视特写与高空鸟瞰平滑运镜插件
│   │   ├── config/bridge.yaml           # ros_gz_bridge 话题映射配置（时钟、传感器、控制指令）
│   │   └── launch/simulation.launch.py  # 启动 Gazebo 服务端/GUI、桥接节点与静态 TF 发布
│   │
│   ├── amphibious_control/              # [第 3 层] 状态估计、水陆执行与控制仲裁层
│   │   ├── amphibious_control/
│   │   │   ├── odom_estimator.py        # GNSS 平面位置/速度 + IMU 姿态融合 -> /odom 与 TF
│   │   │   ├── water_actuator.py        # 水域纵荡/偏航闭环分配左右推进器推力
│   │   │   └── control_manager.py       # 多源速度优先级仲裁（manual > navigation > line）与急停服务
│   │   └── launch/control.launch.py
│   │
│   ├── amphibious_perception/           # [第 4 层] 激光与视觉感知层
│   │   ├── amphibious_perception/
│   │   │   ├── common.py                # 四元数旋转矩阵与 RGB-D 帧时间戳同步工具
│   │   │   ├── terrain_scan.py          # 重力对齐 + 岸坡高度包络地面滤波 -> /scan
│   │   │   ├── cone_detector.py         # HSV 阈值 + 锥度筛选 + 白条同深度合并 -> /vision/cone_points
│   │   │   ├── obstacle_detector.py     # 前向 RGB-D 河面浮木与立柱点云提取 -> /vision/obstacle_points
│   │   │   ├── line_follower.py         # 相机射线地面投影与预瞄曲率跟踪 -> /cmd_vel/line
│   │   │   └── perception_manager.py    # 感知话题健康监测与任务/巡线模式切换管理
│   │   └── launch/perception.launch.py
│   │
│   ├── amphibious_navigation/           # [第 5 层] SLAM 建图、代价地图与任务调度层
│   │   ├── config/mission_slam.yaml     # slam_toolbox 在线异步建图参数
│   │   ├── config/mission_navigation.yaml # Nav2 滚动代价地图（融合 /scan 与视觉障碍层）与 RPP 控制参数
│   │   ├── config/*.rviz                # RViz2 可视化布局（跨域任务 / 城区巡线 / 视觉调试）
│   │   ├── scripts/recon_mission.py     # MissionManager：阶段限速下发、航点调度与闭环回退恢复
│   │   └── launch/navigation.launch.py
│   │
│   └── amphibious_bringup/              # [第 6 层] 顶层系统集成启动层
│       └── launch/
│           ├── mission.launch.py        # 水陆跨域连续自主导航与锥桶避障总入口
│           ├── patrol.launch.py         # 城区闭合黄线视觉巡线 + 在线 SLAM 总入口
│           └── teleop_sim.launch.py     # 键盘遥控驾驶与 rosbag 采集入口
│
├── tools/                               # 容器启动封装、连续地形/河流/城区 SDF 生成器与绘图脚本
├── third_party/                         # 底盘网格、城市建筑模型与泥地 PBR 贴图资源
├── videos/                              # 仿真运行实录视频
└── Dockerfile                           # Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic 镜像定义
```

### 2. 节点、Manager 与话题数据流拓扑图

```text
+---------------------------------------------------------------------------------------+
|                              Gazebo Harmonic (gz sim 8)                               |
|   TrackedVehicle / TrackController  |  WaterSystem  |  FloatingBodySystem  | Sensors  |
+-------------------------------------+-------------------------------------------------+
                                      |  ros_gz_bridge 桥接
                                      |  (/clock, /imu/data, /gnss/fix, /lidar/points,
                                      v   /rgb_0..7/image_raw, /depth_front..rear/*)
      +-------------------------------+--------------------------------+
      |                               |                                |
      v                               v                                v
+--------------------+   +------------------------------------+   +---------------------+
|   odom_estimator   |   |       amphibious_perception        |   | robot_state_pub     |
| - GNSS + IMU 融合  |   | - terrain_scan    -> /scan         |   | - 整车与多传感器    |
| - TF: odom ->      |   | - cone_detector   -> /vision/cone* |   |   静态安装系/光学系 |
|   base_link /      |   | - obstacle_detect -> /vision/obs*  |   +---------------------+
|   base_stabilized  |   | - line_follower   -> /cmd_vel/line |
| - 发布: /odom      |   | - perception_mgr  -> /perception/* |
+---------+----------+   +-----------------+------------------+
          |                                |
          +---------------+----------------+
                          |
                          v
          +------------------------------------------+
          |          amphibious_navigation           |
          | - slam_toolbox (/scan -> /map, map->odom)|
          | - Nav2 双层代价地图 (/scan + /vision/*)  |
          | - Nav2 全局规划器 & RPP 局部路径跟踪     |
          | - mission_manager (航点推进 + 分段限速)  |
          +--------------------+---------------------+
                               | /cmd_vel/navigation
                               v
          +------------------------------------------+
          |             control_manager              |
          |  输入源: /cmd_vel/manual                 |
          |          /cmd_vel/navigation             |
          |          /cmd_vel/line                   |
          |  优先级: manual > navigation > line      |
          |  服  务: /control/emergency_stop         |
          +---------+----------------------+---------+
                    | /cmd_vel             | /cmd_vel + /odom
                    v                      v
          +-------------------+   +------------------+
          | Gazebo 履带驱动器 |   |  water_actuator  | --> /actuators/thruster_forces
          | (陆地牵引与差速)  |   | (水域双推进器)   | --> Gazebo WaterSystem 插件
          +-------------------+   +------------------+
```

---

## 快速开始

### 1. 构建容器与编译工作空间

```bash
docker build -t amphibious-jazzy:course .
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
```

### 2. 生成仿真世界并启动运行

```bash
# 生成水陆连续任务世界与城区闭合巡线世界
./tools/in_container.sh python3 /work/tools/generate_world.py --name mission --environment mission --sensors --profile formal
./tools/in_container.sh python3 /work/tools/generate_world.py --name patrol --environment mission --sensors --profile formal --patrol-line

# 模式一：水陆跨域自主导航 + SLAM 建图 + 锥桶/浮木避障
./tools/in_container.sh ros2 launch amphibious_bringup mission.launch.py rviz:=true
./tools/in_container.sh ros2 service call /mission/start std_srvs/srv/Trigger {}

# 模式二：城区闭合黄线视觉自主巡线返回起点 + 在线建图
./tools/in_container.sh ros2 launch amphibious_bringup patrol.launch.py rviz:=true

# 一键运行并自动录制数据与视频
./tools/run_course.sh mission run_01
./tools/stop_simulation.sh
```

### 3. 键盘遥控与独立域 rosbag 录包回放

```bash
# 启动遥控仿真环境
./tools/in_container.sh ros2 launch amphibious_bringup teleop_sim.launch.py

# 启动键盘控制节点（接入最高优先级 /cmd_vel/manual 通道）
./tools/in_container.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false

# 录制与隔离域回放数据包
./tools/in_container.sh ros2 bag record --use-sim-time -o /evidence/bag_test \
  /clock /tf /tf_static /odom /ground_truth/odom /cmd_vel /imu/data /scan /map
./tools/in_container.sh env ROS_DOMAIN_ID=48 ros2 bag play /evidence/bag_test
```

---

## 模型与纹理资源来源

- 履带底盘与车轮网格：`OpenRobotics / CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1`（Gazebo Fuel v10, CC BY 4.0）
- 城区道路与建筑模型：`osrf/citysim`（Apache-2.0）与 Gazebo Fuel 市政设施模型（CC0）
- 越野泥地材质贴图：Poly Haven `Brown Mud 02` PBR 贴图（CC0）
