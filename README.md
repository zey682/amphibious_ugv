# 城市侦察水陆两栖履带平台

环境为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。工作空间挂载到容器 `/work`，`大作业资料/实时记录` 挂载到 `/evidence`。所有公开模型、纹理及许可证随源码保存，场景生成后使用本地资源。

路线从郊区泥土地出发，经起伏地形和缓坡进入河流，在断桥旁绕开漂浮枯木，上岸后通过第二段泥地，沿道路进入城市。车型采用公开的 CSIRO-Data61 / BIA5 OzBot ATR 车体 CAD，新增密封浮体、双推进器、实体传感器支架。

## 构建和运行

```bash
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
./tools/in_container.sh python3 /work/tools/generate_world.py --name mission --environment mission --sensors --profile formal
./tools/stop_simulation.sh
python3 tools/run_mission_trial.py 任务运行
```

最后一条会启动整车、在线 SLAM、Nav2、RGB-D 障碍检测，先开启 rosbag、测量和真实相机录像，再调用 `/mission/start`。一次只运行一套仿真。输出目录必须使用未运行过的名称，防止覆盖原始记录。正式完整任务已完成，验收结果见下表；新运行仍以本次目录 `mission_summary.json` 及真值独立评价为准。

运行结束后仿真保留供界面检查，执行 `./tools/stop_simulation.sh` 结束。录像原帧来自 Gazebo 的独立第三人称相机；按消息仿真时间编码，丢帧时保留上一实际画面，元数据记录间隔，不能把合成画面当作运行结果。

```bash
./tools/in_container.sh rviz2 -d /work/src/amphibious_navigation/config/vision.rviz --ros-args -p use_sim_time:=true
./tools/in_container.sh ros2 run rqt_image_view rqt_image_view /vision/obstacle_debug
./tools/in_container.sh ros2 service call /mission/hold std_srvs/srv/SetBool '{data: true}'
./tools/in_container.sh ros2 service call /mission/hold std_srvs/srv/SetBool '{data: false}'
```

## 实际动力与定位

陆地牵引由 Gazebo 官方 `TrackedVehicle`、`TrackController` 通过左右履带接触速度与摩擦约束产生。每侧36片可见链板及轮辐动画使用对应 TrackController 实际限速后行程驱动；物理碰撞采用连续履带近似，没有逐节链板啮合求解。没有给车体设置位姿或质心速度来代替行驶。

水中按浸没体积分布施加浮力、恢复力矩、阻力，以及左右实际安装点上的推进力。推进器以 GNSS/IMU 里程反馈调节左右请求力，水动力插件在真实安装点施力，导航反馈来自 GNSS、IMU、激光和相机消息。浮木是自由动态刚体，有真实碰撞和分布浮力，允许缓慢漂移。水面微波纹是视觉几何，不等于波浪载荷或流体求解。泥地具有真实起伏碰撞，但不模拟土壤塑性变形。

原始履带等效里程保留 `/track/odom_raw`。最终 `/odom` 使用模拟 GNSS 位置、实际 IMU 姿态及短时履带速度插值；水上不把履带速度直接当作船速。GNSS带测量噪声，静态散布由实际接收数据核验。在线 SLAM 读取重力对齐并去地面的128层雷达数据。`/ground_truth/odom` 仅供独立记录和结果评价，连续任务导航不订阅该话题。相机巡线节点另订阅真值只写评价CSV，控制及返回判据使用图像与GNSS/IMU定位。

## 键盘与记录

```bash
docker exec -it amphibious-jazzy bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false
```

使用 `i` 前进、`,` 后退、`j/l` 转向、`k` 停车。仲裁优先级为手动、导航、巡线；0.4秒无新命令清零。水中切断推进后仍会惯性滑行。

```bash
./tools/in_container.sh ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: true}'
./tools/in_container.sh ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: false}'
./tools/in_container.sh ros2 bag record --use-sim-time -o /evidence/录包 /clock /tf /tf_static /odom /cmd_vel /map /scan
./tools/in_container.sh env ROS_DOMAIN_ID=48 ros2 bag play /evidence/录包
```

在隔离域48回放可避免旧速度指令进入当前车辆。报告和录像的真实结果放在工作区外的 `大作业资料`，源码包内不包含日志、生成目录、FIFO、构建缓存或历史报告。依赖见 Dockerfile；报告导出另需 LibreOffice Writer/UNO、python-docx、字体和 Pillow。Dockerfile 是环境重建配方，当前实测使用本地运行镜像，不宣称已从互联网重新完整构建镜像。


## 已完成的正式实验

| 项目 | 实际结果 | 数据目录（实时记录下） |
|---|---|---|
| 连续侦察 | 217.818s，85.9466m，停止后目标误差0.2317m | 06_连续任务/数据/完整城市侦察 |
| 城区相机巡线返回 | 217.488s，实际65.2184m，横向RMSE0.04339m，停止后返回误差0.1516m | 07_城区巡线返回/数据/自主巡线 |
| 传感器 | 8RGB、2RGB-D、IMU、GNSS、128层激光及实际TF已接收核验 | 01_公开模型与装配/数据/传感器验收 |

连续任务监测的三根浮木及道路锥桶无记录车辆接触，相关真实发布端已核验。完整评价保留采样与几何方法边界。视觉为颜色/锥形/深度算法，与激光融合形成代价梯度闭环；没有声称使用YOLO。

便捷运行入口：`./tools/run_course.sh mission 新名称` 或 `./tools/run_course.sh patrol 新名称`。两种任务分别生成正式连续场景或同一城市的闭合标线场景，先记录再行驶。运行后可启动 `mission.rviz` 或 `patrol.rviz` 查看地图与轨迹。

容器重建：`docker build -t amphibious-jazzy:course .`，随后执行 `tools/start_container.sh`。首次下载系统依赖需要网络；模型、纹理及许可证均已本地化。报告导出工具依赖见 `docs/报告版式说明.md`。
