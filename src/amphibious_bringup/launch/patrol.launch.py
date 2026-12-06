"""Bring up urban closed-loop camera line-following patrol with online SLAM."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    gazebo = Path(get_package_share_directory('amphibious_gazebo'))
    control = Path(get_package_share_directory('amphibious_control'))
    perception = Path(get_package_share_directory('amphibious_perception'))
    nav = Path(get_package_share_directory('amphibious_navigation'))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='/work/generated/patrol.sdf'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('output', default_value='/evidence/07_城区巡线返回/数据/自主巡线'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/simulation.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / 'launch/control.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perception / 'launch/perception.launch.py')),
            launch_arguments={'mode': 'patrol', 'output': LaunchConfiguration('output')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'launch/navigation.launch.py')),
            launch_arguments={'enable_nav2': 'false', 'enable_mission': 'false'}.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(nav / 'config/patrol.rviz')],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
