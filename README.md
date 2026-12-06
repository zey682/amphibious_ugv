# amphibious_ugv

Tracked amphibious unmanned ground vehicle simulation stack built on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8)**.

The platform combines a parameterized tracked chassis (`OzBot ATR` mesh + sealed lower hull + dual stern thrusters), a 360° multi-sensor suite (8 surround RGB cameras, 2 RGB-D cameras, 128-beam 3D LiDAR, IMU, GNSS), custom Gazebo C++ hydrodynamics and track-pad articulation plugins, GNSS/IMU-fused planar odometry, slope-aware LiDAR ground filtering, RGB-D cone/debris costmap perception, online `slam_toolbox` mapping, Nav2 cross-domain navigation, and closed-loop visual line following.

## Demo Videos

- Cross-domain mission (muddy off-road → broken-bridge river crossing around floating logs → urban cone avoidance): [videos/城市侦察_完整运行.mp4](videos/城市侦察_完整运行.mp4)
- Urban closed-loop line following (camera yellow-line tracking and return to start): [videos/城区巡线返回.mp4](videos/城区巡线返回.mp4)

---

## System Architecture

### 1. Layered ROS 2 Package Structure

```text
amphibious_ugv/
├── src/
│   ├── amphibious_description/          # [Layer 1] Robot & Sensor Model
│   │   ├── config/vehicle.yaml          # Hull/track geometry, mass, scale & water bounds
│   │   ├── meshes/                      # ozbot_chassis.dae, track.stl, flotation_hull.stl
│   │   ├── urdf/amphibious.urdf.xacro   # Parameterized chassis, tracks, thrusters & inertia
│   │   ├── urdf/sensors.xacro           # 8x RGB, 2x RGB-D, 128-beam LiDAR, IMU, GNSS & mounts
│   │   └── launch/display.launch.py     # Standalone URDF/TF inspection in RViz2
│   │
│   ├── amphibious_gazebo/               # [Layer 2] Physics Plugins & Sim Bridge
│   │   ├── src/water_system.cpp         # 10x6x6 hull buoyancy, drag & dual-thruster wrench
│   │   ├── src/floating_body_system.cpp # 1440-cell cylindrical buoyancy for drifting logs
│   │   ├── src/track_visual_system.cpp  # 36-pad belt circulation & road-wheel spoke spin
│   │   ├── config/bridge.yaml           # ros_gz_bridge topic mappings (/clock, sensors, cmd)
│   │   └── launch/simulation.launch.py  # Gazebo server/GUI + bridge + robot_state_publisher
│   │
│   ├── amphibious_control/              # [Layer 3] Estimation, Thrusters & Arbitration
│   │   ├── amphibious_control/
│   │   │   ├── odom_estimator.py        # IMU heading + GNSS position/velocity fusion -> /odom
│   │   │   ├── water_actuator.py        # Closed-loop left/right water thruster force driver
│   │   │   └── control_manager.py       # Priority mux (manual > navigation > line) + E-stop
│   │   └── launch/control.launch.py
│   │
│   ├── amphibious_perception/           # [Layer 4] LiDAR & RGB-D Perception
│   │   ├── amphibious_perception/
│   │   │   ├── common.py                # Quaternion rotation & RGB-D stamp synchronizer
│   │   │   ├── terrain_scan.py          # Gravity-aligned slope envelope filter -> /scan
│   │   │   ├── cone_detector.py         # HSV + taper + white-band merge + depth -> /vision/cone_points
│   │   │   ├── obstacle_detector.py     # RGB-D floating log & marker cloud -> /vision/obstacle_points
│   │   │   ├── line_follower.py         # Camera ray-ground projection & pure-pursuit curvature
│   │   │   └── perception_manager.py    # Stream health monitor & mission/patrol mode switch
│   │   └── launch/perception.launch.py
│   │
│   ├── amphibious_navigation/           # [Layer 5] SLAM, Costmap & Mission Manager
│   │   ├── config/mission_slam.yaml     # slam_toolbox online async mapping parameters
│   │   ├── config/mission_navigation.yaml # Nav2 rolling costmaps (LiDAR + RGB-D layers) & RPP
│   │   ├── config/*.rviz                # RViz2 layouts (mission / patrol / vision)
│   │   ├── scripts/recon_mission.py     # MissionManager: phase speed limits & waypoint dispatch
│   │   └── launch/navigation.launch.py
│   │
│   └── amphibious_bringup/              # [Layer 6] Top-Level Entry Launches
│       └── launch/
│           ├── mission.launch.py        # Full off-road + river + city autonomous mission
│           ├── patrol.launch.py         # Urban closed-loop visual line patrol + SLAM
│           └── teleop_sim.launch.py     # Manual keyboard driving & rosbag setup
│
├── tools/                               # Container wrapper, SDF world generator & plotting
├── third_party/                         # Upstream meshes & PBR textures
├── videos/                              # Recorded simulation runs
└── Dockerfile                           # Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic image
```

### 2. Node, Manager & Dataflow Topology

```text
+-----------------------------------------------------------------------------------+
|                            Gazebo Harmonic (gz sim 8)                             |
|  TrackedVehicle / TrackController | WaterSystem | FloatingBodySystem | Sensors    |
+-----------------------------------+-----------------------------------------------+
                                    |  ros_gz_bridge (/clock, /imu/data, /gnss/fix,
                                    v  /lidar/points, /rgb_0..7, /depth_front..rear)
     +------------------------------+-------------------------------+
     |                              |                               |
     v                              v                               v
+--------------------+   +----------------------------------+   +-------------------+
|  odom_estimator    |   |      amphibious_perception       |   | robot_state_pub   |
|  - IMU + GNSS      |   |  - terrain_scan  ------> /scan   |   | - static sensor   |
|  - TF: odom ->     |   |  - cone_detector ------> /vision |   |   & optical TFs   |
|    base_link /     |   |  - obstacle_detector     /*_pts  |   +-------------------+
|    base_stabilized |   |  - line_follower ------> /cmd_vel/line
|  - Pub: /odom      |   |  - perception_manager -> /perception/status
+---------+----------+   +-----------------+----------------+
          |                                |
          +---------------+----------------+
                          |
                          v
          +----------------------------------------+
          |         amphibious_navigation          |
          |  - slam_toolbox (/scan -> /map, TF)    |
          |  - Nav2 Costmaps (/scan + /vision/*)   |
          |  - Nav2 Planner & RPP Controller       |
          |  - mission_manager (/speed_limit, BT)  |
          +-------------------+--------------------+
                              | /cmd_vel/navigation
                              v
          +----------------------------------------+
          |            control_manager             |
          |  Priority: manual > navigation > line  |
          |  Service : /control/emergency_stop     |
          +---------+--------------------+---------+
                    | /cmd_vel           | /cmd_vel + /odom
                    v                    v
          +-------------------+  +-----------------+
          | Gazebo TrackedVeh |  | water_actuator  | --> /actuators/thruster_forces
          | (Land Traction)   |  | (Water Thrust)  | --> Gazebo WaterSystem
          +-------------------+  +-----------------+
```

---

## Quick Start

### 1. Build

```bash
docker build -t amphibious-jazzy:course .
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
```

### 2. Generate Worlds & Launch

```bash
# Generate connected terrain/river/city SDF worlds
./tools/in_container.sh python3 /work/tools/generate_world.py --name mission --environment mission --sensors --profile formal
./tools/in_container.sh python3 /work/tools/generate_world.py --name patrol --environment mission --sensors --profile formal --patrol-line

# Option A: Full cross-domain autonomous mission
./tools/in_container.sh ros2 launch amphibious_bringup mission.launch.py rviz:=true
./tools/in_container.sh ros2 service call /mission/start std_srvs/srv/Trigger {}

# Option B: Urban closed-loop camera line following
./tools/in_container.sh ros2 launch amphibious_bringup patrol.launch.py rviz:=true

# Option C: One-command automated run with rosbag & video recording
./tools/run_course.sh mission run_01
./tools/stop_simulation.sh
```

### 3. Keyboard Teleop & Isolated Bag Replay

```bash
./tools/in_container.sh ros2 launch amphibious_bringup teleop_sim.launch.py

./tools/in_container.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false

# Record and replay in an isolated ROS_DOMAIN_ID
./tools/in_container.sh ros2 bag record --use-sim-time -o /evidence/bag_test \
  /clock /tf /tf_static /odom /ground_truth/odom /cmd_vel /imu/data /scan /map
./tools/in_container.sh env ROS_DOMAIN_ID=48 ros2 bag play /evidence/bag_test
```

---

## Asset Credits

- Chassis & track meshes: `OpenRobotics / CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1` (Gazebo Fuel v10, CC BY 4.0)
- Urban street layout & buildings: `osrf/citysim` (Apache-2.0) and Gazebo Fuel urban props (CC0)
- Terrain & surface textures: Poly Haven `Brown Mud 02` PBR maps (CC0)
