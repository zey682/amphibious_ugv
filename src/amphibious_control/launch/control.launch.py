"""Launch control layer: state estimation, thruster driver, and velocity arbitration."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amphibious_control',
            executable='odom_estimator',
            name='odom_estimator',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='amphibious_control',
            executable='water_actuator',
            name='water_actuator',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='amphibious_control',
            executable='control_manager',
            name='control_manager',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
