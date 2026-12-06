# 城市侦察水陆两栖履带平台（ROS 2 Jazzy + Gazebo Harmonic）

基于 **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (8.15.0)** 构建的履带式水陆两栖无人车仿真与自主导航系统。  
车辆以公开 **CSIRO-Data61 / BIA5 OzBot ATR**（Fuel v10, CC BY 4.0）车体几何为基础，完成参数化 URDF/Xacro 建模、密封下船体与双水上推进器改装，以及 8 环向 RGB + 2 RGB-D + 128 线 GPU LiDAR + IMU + GNSS 全覆盖感知装配；在同一连续场景中支持越野起伏泥地、断桥河道渡河绕浮木、城市街区锥桶代价地图避障与城区闭合巡线返回。

---

## 仓库分层架构（Standard ROS 2 Layered Workspace）

```text
amphibious_ws/
├── src/
│   ├── amphibious_description/   # [L1 模型层] URDF/Xacro、参数配置 vehicle.yaml、mesh 与 display.launch.py
│   ├── amphibious_gazebo/        # [L2 仿真层] Gazebo 插件(水动力/浮体/履带链板动画)、bridge.yaml 与 simulation.launch.py
│   ├── amphibious_control/       # [L3 控制层] odom_estimator、water_actuator、control_manager 与 control.launch.py
│   ├── amphibious_perception/    # [L4 感知层] terrain_scan、cone_detector、obstacle_detector、line_follower、perception_manager
│   ├── amphibious_navigation/    # [L5 规划层] slam_toolbox/Nav2 参数、RViz 配置、mission_manager 与 navigation.launch.py
│   └── amphibious_bringup/       # [L6 集成层] 顶层系统入口：mission.launch.py / patrol.launch.py / teleop_sim.launch.py
├── third_party/                  # 公开原始模型、citysim 街网、材质贴图与许可证
├── tools/                        # 场景生成、录包/录像、独立几何及GJK评价、报告导出工具
├── docs/                         # 设计说明与常用指令文档
└── Dockerfile                    # Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic 构建配方
```

各核心业务域均采用 **Manager 模式** 分层解耦：
- `control_manager`（`amphibious_control`）：手动 `/cmd_vel/manual`、导航 `/cmd_vel/navigation`、巡线 `/cmd_vel/line` 优先级仲裁、超时清零与急停服务 `/control/emergency_stop`。
- `perception_manager`（`amphibious_perception`）：汇总 `/scan`、视觉障碍/锥桶检测与巡线状态，发布 `/perception/ready`、`/perception/status` 与巡线保持服务 `/perception/hold_line`。
- `mission_manager`（`amphibious_navigation`，兼容别名 `recon_mission`）：管理阶段切换、Nav2 目标点调度、占用路点跳过与任务状态机 `/mission/start`。

---

## 快速构建与启动

### 1. 容器构建与工作空间编译

```bash
docker build -t amphibious-jazzy:course .
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
```

### 2. 分层 Launch 入口（`amphibious_bringup`）

```bash
# 完整水陆跨域侦察（越野泥地 → 渡河绕浮木 → 城市锥桶避障 + SLAM）
./tools/in_container.sh ros2 launch amphibious_bringup mission.launch.py

# 城区闭合黄色标线巡线返回起点 + SLAM
./tools/in_container.sh ros2 launch amphibious_bringup patrol.launch.py

# 手动键盘驾驶与 rosbag 录包测试环境
./tools/in_container.sh ros2 launch amphibious_bringup teleop_sim.launch.py

# 仅预览 URDF/Xacro 模型与传感器 TF 树
./tools/in_container.sh ros2 launch amphibious_description display.launch.py
```

### 3. 一键复现课程实验脚本（含自动录包、录像与元数据快照）

```bash
./tools/run_course.sh mission 侦察演示
./tools/stop_simulation.sh

./tools/run_course.sh patrol 巡线演示
./tools/stop_simulation.sh
```

> 每次运行请指定新的实验名称，避免覆盖已有记录。

---

## 手动键盘控制与 rosbag 隔离回放

```bash
# 键盘控制（重映射至 control_manager 手动入口）
./tools/in_container.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false

# 录制关键话题
./tools/in_container.sh ros2 bag record --use-sim-time -o /evidence/new_bag \
  /clock /tf /tf_static /odom /ground_truth/odom /cmd_vel /imu/data /scan /map

# 隔离 ROS_DOMAIN_ID 回放（防止历史指令串入当前车辆）
./tools/in_container.sh env ROS_DOMAIN_ID=48 ros2 bag play /evidence/new_bag
```

---

## 实测验收指标摘要

| 实验项目 | 实测指标 | 记录目录（`大作业资料/实时记录`） |
|---|---|---|
| **水陆跨域连续侦察** | 用时 `217.818s`，真实行程 `85.9466m`，停车末端误差 `0.2317m`，监测浮木/锥桶 `0` 接触 | `06_连续任务/数据/完整城市侦察` |
| **城区闭合巡线返回** | 用时 `217.488s`，真实行程 `65.2184m`，横向跟踪 RMSE `0.04339m`，丢线 `0` 帧，返回误差 `0.1516m` | `07_城区巡线返回/数据/自主巡线` |
| **全套传感器装配** | 8 RGB + 2 RGB-D + 128 线激光 + IMU + GNSS 共 24 个核心话题、TF 与光心净空核验通过 | `01_公开模型与装配/数据/传感器验收` |
| **源码编译** | 6 个 ROS 2 功能包（含 `amphibious_bringup`）独立 `colcon build` 全通过 | `amphibious_ws` |

---

## 许可与致谢

- 本仓库代码遵循 `LICENSE`（Apache-2.0）。
- 公开模型（CSIRO-Data61 / BIA5 OzBot ATR，CC BY 4.0）、OSRF `citysim`（Apache-2.0）、Fuel 城市资产（CC0）及 Poly Haven 泥土贴图（CC0）版权与归属说明见 [THIRD_PARTY.md](THIRD_PARTY.md)。
