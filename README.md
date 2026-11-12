# 履带式水陆两栖课程平台

目标环境：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。当前开发容器为 `amphibious-jazzy`，代码挂载到 `/work`，过程记录挂载到 `/evidence`。

```bash
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
./tools/in_container.sh python3 /work/tools/generate_world.py --name course --sensors --profile formal --pose 0 -4 .05 0 0 0
./tools/in_container.sh ros2 launch amphibious_gazebo simulation.launch.py world:=/work/generated/course.sdf
# 在另一终端启动建图，再运行相机巡线
./tools/in_container.sh ros2 launch amphibious_navigation mapping.launch.py
./tools/in_container.sh ros2 run amphibious_perception line_follower --ros-args -p use_sim_time:=true -p output:=/evidence/07_自主巡线/数据/新实验
./tools/in_container.sh rviz2 -d /work/src/amphibious_navigation/config/course.rviz --ros-args -p use_sim_time:=true
```

不要同时运行两个巡线节点。停止实验时应向实际节点进程发送 SIGINT，不能只停止 `ros2 run` 外层进程。实验输出目录使用新名称，避免覆盖原始记录。

外观来源、许可与修改见 `THIRD_PARTY.md`（位于 description 包）；车辆尺寸在 `src/amphibious_description/config/vehicle.yaml`。履带使用 Gazebo 官方接触驱动，水体插件是分片浮力、阻力和差动水平推进的工程近似，不能当作真实水动力认证。原始模型是陆地机器人，本项目是两栖改装仿真。

当前验收状态及证据索引位于工作区外的 `大作业资料/实施记录_履带版/进度.md`。未验收功能不作为已完成成果。

## 一条命令运行

先停止前一次仿真，防止两个控制器同时发布：

```bash
./tools/stop_simulation.sh
./tools/run_course.sh baseline    # 在线建图 + 相机巡线返回
./tools/run_course.sh vision      # 已存地图 AMCL + 视觉代价地图 + Nav2 绕行
./tools/run_course.sh vision_off  # 同场景关闭视觉输入的对照
```

这三条运行命令每次选一条。脚本自动生成场景并使用带时间戳的新数据目录。`Ctrl+C` 后如仍有节点，执行停止脚本。视觉重入目标在 `avoidance_task.py` 中配置，仅适用于当前圆形跑道。

新机器可以 `docker build -t amphibious-jazzy:course .` 后执行 `./tools/start_container.sh`。Dockerfile 是环境重建说明，当前实测环境来自本机已有 Jazzy 容器；不能把前者写成已经从互联网重新构建验证。已有容器需要先启动，再执行构建命令。源代码压缩包附带保存的 SLAM 地图，无需额外下载模型。

键盘控制需交互终端：

```bash
docker exec -it amphibious-jazzy bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.2 -p turn:=0.3
```

按住或重复按方向键行驶，`k` 停止；仲裁器在 0.4 s 没有新命令后清零。急停/解除：

```bash
./tools/in_container.sh ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: true}'
./tools/in_container.sh ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: false}'
```

解除急停不会恢复旧命令。水上急停只切断推进，仍会惯性滑行。

实验设计和局限见 `docs/实验说明.md`。正式实验相机为 320×240、5 Hz，雷达为 360×128 层；实际接收频率见 sensor_validation.json。`debug` 配置降低图像和水平采样，但不减少雷达垂直层数。
