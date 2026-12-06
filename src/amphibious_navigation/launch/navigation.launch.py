"""Launch navigation layer: slam_toolbox, Nav2 servers, and mission_manager."""
from datetime import datetime, timezone, timedelta
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _setup(context):
    nav = Path(get_package_share_directory('amphibious_navigation'))
    params = str(nav / 'config/mission_navigation.yaml')
    enable_nav2 = IfCondition(LaunchConfiguration('enable_nav2'))
    enable_mission = IfCondition(LaunchConfiguration('enable_mission'))

    nodes = [
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[str(nav / 'config/mission_slam.yaml')],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='mission_mapping_lifecycle_manager',
            parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['slam_toolbox'], 'bond_timeout': 0.0}],
            output='screen',
        ),
    ]

    nav2_servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    for package, executable in nav2_servers:
        nodes.append(Node(
            package=package,
            executable=executable,
            name=executable,
            condition=enable_nav2,
            parameters=[params],
            remappings=[('cmd_vel', '/cmd_vel/navigation')],
            output='screen',
        ))

    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='mission_navigation_lifecycle_manager',
        condition=enable_nav2,
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [name for _, name in nav2_servers],
            'bond_timeout': 0.0,
        }],
        output='screen',
    ))

    nodes.append(Node(
        package='amphibious_navigation',
        executable='mission_manager',
        name='mission_manager',
        condition=enable_mission,
        parameters=[{
            'use_sim_time': True,
            'manifest': LaunchConfiguration('manifest').perform(context),
            'output': LaunchConfiguration('output').perform(context),
            'autostart': LaunchConfiguration('autostart').perform(context).lower() == 'true',
            'final_world_x': float(LaunchConfiguration('final_world_x').perform(context)),
            'require_camera': LaunchConfiguration('require_camera').perform(context).lower() == 'true',
        }],
        output='screen',
    ))
    return nodes


def generate_launch_description():
    stamp = datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
    return LaunchDescription([
        DeclareLaunchArgument('manifest', default_value='/work/generated/mission_scene_manifest.json'),
        DeclareLaunchArgument('output', default_value=f'/evidence/06_连续任务/数据/任务_{stamp}'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('require_camera', default_value='true'),
        DeclareLaunchArgument('final_world_x', default_value='64.0'),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument('enable_mission', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
