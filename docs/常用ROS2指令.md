# 本项目常用 ROS 2 指令

以下 ROS 命令在容器内执行，先 `source /opt/ros/jazzy/setup.bash` 和 `source /work/install/setup.bash`。主机可以加前缀 `./tools/in_container.sh`。

| 目的 | 命令 | 输出判据 |
|---|---|---|
| 列节点 | `ros2 node list` | 有桥接、状态发布、控制和任务节点 |
| 话题及类型 | `ros2 topic list -t` | 话题名不能代替实际接收检查 |
| 查看订阅关系 | `ros2 topic info /rgb_0/image --verbose` | 发布者类型及 QoS 匹配 |
| 相机频率 | `ros2 topic hz /rgb_0/image` | 同时区分墙钟频率与仿真时间频率 |
| 雷达层数 | `ros2 topic echo /lidar/points --once --field height` | 输出 128 |
| 雷达字段 | `ros2 topic echo /lidar/points --once --field fields` | 含 x/y/z/intensity/ring |
| TF | `ros2 run tf2_ros tf2_echo base_link depth_front_optical` | 传感器静态外参可查询 |
| SLAM 状态 | `ros2 lifecycle get /slam_toolbox` | active |
| 手动速度 | `ros2 topic pub -r 10 /cmd_vel/manual geometry_msgs/msg/Twist '{linear: {x: 0.2}}'` | 车体前进，结束后超时停止 |
| 急停 | `ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: true}'` | 返回 success，输出归零 |
| 解除急停 | `ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: false}'` | 等待新命令，不恢复旧命令 |
| 录包 | `ros2 bag record --use-sim-time -o /evidence/new_bag /clock /tf /tf_static /odom /ground_truth/odom /cmd_vel /scan /map` | 用新目录，Ctrl+C 正常写完索引 |
| 包信息 | `ros2 bag info /evidence/new_bag` | 非空消息数、时长和话题列表 |
| 隔离回放 | `ROS_DOMAIN_ID=48 ros2 bag play /evidence/new_bag --clock 50 --topics /clock /ground_truth/odom /map /tf /tf_static` | 不回放 cmd_vel 到正在运行的车辆 |
| 保存地图 | `ros2 run nav2_map_server map_saver_cli -f /evidence/new_map --ros-args -p use_sim_time:=true` | 生成 PGM 与 YAML |
| 可视化 | `rviz2 -d /work/src/amphibious_navigation/config/mission.rviz --ros-args -p use_sim_time:=true` | 地图、模型、TF、轨迹 |
| 计算图 | `ros2 run rqt_graph rqt_graph` | DDS 发现后刷新，取消隐藏叶子话题可展开连接 |
| 实时曲线 | `ros2 run rqt_plot rqt_plot /ground_truth/odom/pose/pose/position/x /ground_truth/odom/twist/twist/linear/x` | 出现实际变化曲线 |

`tools/rqt_plot_ready.py` 在原 rqt_plot 插件上增加发现后订阅、基于消息 header.stamp 的相对时间与坐标轴标注。`tools/plot_trials.py` 从保留的 CSV 导出各物理量独立坐标轴的 PNG/PDF。前者是运行截图，后者是报告曲线，两者在文档中分别标识。


## 任务与城区巡线

主机工作目录为 `amphibious_ws`：

```bash
./tools/run_course.sh mission 侦察演示
./tools/stop_simulation.sh
./tools/run_course.sh patrol 巡线演示
./tools/in_container.sh ros2 topic echo /line/state
./tools/in_container.sh rviz2 -d /work/src/amphibious_navigation/config/patrol.rviz --ros-args -p use_sim_time:=true
./tools/stop_simulation.sh
```

运行名称必须未使用过。录像、bag和运行前源码哈希自动写入对应阶段的数据子目录。`ros2 bag` 是ROS 2中对应 record/play 的正式命令。
