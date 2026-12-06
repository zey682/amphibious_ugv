# ROS 2 水陆两栖履带无人车仿真与自主导航

北京理工大学《ROS 编程技术》课程大作业项目，基于 **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic** 实现。  
车辆基于公开 OzBot ATR 履带底盘模型完成参数化 URDF/Xacro 建模，改装密封下船体、双水上推进器以及 8 路环视 RGB 相机、2 路 RGB-D 相机、128 线激光雷达、IMU 与 GNSS；在同一连续场景中实现越野起伏泥地行驶、断桥河道渡河绕浮木、城市道路锥桶视觉识别避障以及城区闭合标线自主巡线返回起点。

## 演示视频

- 水陆跨域连续侦察（越野泥地 → 渡河绕浮木 → 城区锥桶视觉避障）：[videos/城市侦察_完整运行.mp4](videos/城市侦察_完整运行.mp4)
- 城区闭合巡线返回起点（前向相机识别黄线巡检一圈并返回停车）：[videos/城区巡线返回.mp4](videos/城区巡线返回.mp4)

## 工作空间结构

```text
amphibious_ugv/
├── src/
│   ├── amphibious_description/   # 整车与传感器 URDF/Xacro、尺寸参数、mesh 模型
│   ├── amphibious_gazebo/        # 水动力/浮体/履带链板动画插件、ros_gz_bridge 配置
│   ├── amphibious_control/       # GNSS/IMU 里程估计、推进器控制与 control_manager
│   ├── amphibious_perception/    # 坡面点云滤波、RGB-D 锥桶/障碍检测、视觉巡线与 perception_manager
│   ├── amphibious_navigation/    # slam_toolbox 与 Nav2 配置、mission_manager 任务管理
│   └── amphibious_bringup/       # 顶层统一启动入口（mission / patrol / teleop_sim）
├── tools/                        # 容器启动、场景生成、录包录像与曲线绘制脚本
├── videos/                       # 完整仿真运行演示视频
├── third_party/                  # 公开原始模型与场景贴图素材
└── Dockerfile                    # 容器环境配置
```

## 编译与运行

```bash
# 启动容器并编译全部 6 个功能包
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2

# 生成仿真场景并一键运行完整水陆侦察任务（或城区巡线任务）
./tools/run_course.sh mission 侦察测试
./tools/stop_simulation.sh

./tools/run_course.sh patrol 巡线测试
./tools/stop_simulation.sh
```

也可以直接通过 `amphibious_bringup` 按模块启动：

```bash
# 水陆跨域连续侦察 + SLAM + Nav2
./tools/in_container.sh ros2 launch amphibious_bringup mission.launch.py

# 城区闭合黄色标线巡线 + SLAM
./tools/in_container.sh ros2 launch amphibious_bringup patrol.launch.py

# 手动键盘控制测试
./tools/in_container.sh ros2 launch amphibious_bringup teleop_sim.launch.py
./tools/in_container.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false
```

## 公开素材来源说明

- 车体与履带原始网格：`OpenRobotics / CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1`（Gazebo Fuel v10，CC BY 4.0）
- 城市道路与建筑布局：`osrf/citysim`（Apache-2.0）及 Gazebo Fuel 公开建筑/街具模型（CC0）
- 泥地与自然环境贴图：Poly Haven `Brown Mud 02` 等公开材质（CC0）
