"""Backward-compatible wrapper delegating to layered bringup launches."""
from datetime import datetime, timezone, timedelta
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    gazebo = Path(get_package_share_directory('amphibious_gazebo'))
    control = Path(get_package_share_directory('amphibious_control'))
    perception = Path(get_package_share_directory('amphibious_perception'))
    nav = Path(get_package_share_directory('amphibious_navigation'))
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='/work/generated/mission.sdf'),
        DeclareLaunchArgument('manifest', default_value='/work/generated/mission_scene_manifest.json'),
        DeclareLaunchArgument('output', default_value=f'/evidence/06_连续任务/数据/任务_{stamp}'),
        DeclareLaunchArgument('simulation', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('require_camera', default_value='true'),
        DeclareLaunchArgument('final_world_x', default_value='64.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch/simulation.launch.py')),
            condition=IfCondition(LaunchConfiguration('simulation')),
            launch_arguments={'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / 'launch/control.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perception / 'launch/perception.launch.py')),
            launch_arguments={'mode': 'mission', 'output': LaunchConfiguration('output')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav / 'launch/navigation.launch.py')),
            launch_arguments={
                'manifest': LaunchConfiguration('manifest'),
                'output': LaunchConfiguration('output'),
                'autostart': LaunchConfiguration('autostart'),
                'require_camera': LaunchConfiguration('require_camera'),
                'final_world_x': LaunchConfiguration('final_world_x'),
            }.items(),
        ),
    ])
