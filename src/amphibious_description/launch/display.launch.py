"""Standalone RViz preview for amphibious URDF/Xacro model and TF tree."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    desc_dir = Path(get_package_share_directory('amphibious_description'))
    xacro_file = str(desc_dir / 'urdf/amphibious.urdf.xacro')
    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' sensors:=', LaunchConfiguration('sensors'),
            ' sensor_profile:=', LaunchConfiguration('sensor_profile'),
            ' scale:=', LaunchConfiguration('scale'),
        ]),
        value_type=str,
    )
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='true'),
        DeclareLaunchArgument('sensor_profile', default_value='formal'),
        DeclareLaunchArgument('scale', default_value='1.0'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
        ),
    ])
