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
