"""Launch perception layer: lidar terrain filter, RGB-D detectors, line follower, and manager."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    output = LaunchConfiguration('output')
    is_mission = IfCondition(PythonExpression(["'", mode, "' == 'mission'"]))
    is_patrol = IfCondition(PythonExpression(["'", mode, "' == 'patrol'"]))

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mission'),
        DeclareLaunchArgument('output', default_value='/evidence/06_连续任务/数据/任务运行'),
        Node(
            package='amphibious_perception',
            executable='terrain_scan',
            name='terrain_scan',
            parameters=[{
                'use_sim_time': True,
                'target_frame': 'base_stabilized',
                'cell_size': 0.55,
                'min_height': 0.15,
                'max_height': 2.0,
                'ground_clearance': 0.18,
                'maximum_ground_slope': 0.35,
                'neighbor_steps': 4,
                'range_min': 1.05,
                'range_max': 27.0,
            }],
            output='screen',
        ),
        Node(
            package='amphibious_perception',
            executable='cone_detector',
            name='cone_detector',
            condition=is_mission,
            parameters=[{'use_sim_time': True, 'output': [output, '/锥桶检测']}],
            output='screen',
        ),
        Node(
            package='amphibious_perception',
            executable='obstacle_detector',
            name='obstacle_detector',
            condition=is_mission,
            parameters=[{'use_sim_time': True, 'output': output}],
            output='screen',
        ),
        Node(
            package='amphibious_perception',
            executable='line_follower',
            name='line_follower',
            condition=is_patrol,
            parameters=[{
                'use_sim_time': True,
                'speed': 0.30,
                'lookahead': 1.10,
                'output': output,
                'localization_source': 'GNSS/IMU odometry',
                'completion_frame': 'odom',
            }],
            output='screen',
        ),
        Node(
            package='amphibious_perception',
            executable='perception_manager',
            name='perception_manager',
            parameters=[{'use_sim_time': True, 'mode': mode}],
            output='screen',
        ),
    ])
