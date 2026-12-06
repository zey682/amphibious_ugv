"""Launch Gazebo Harmonic, ros_gz_bridge, and robot_state_publisher."""
from pathlib import Path
import subprocess
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _resolve_urdf(urdf_arg: str, sensors: str, profile: str, scale: str) -> str:
    if urdf_arg and Path(urdf_arg).is_file():
        return Path(urdf_arg).read_text()
    fallback = Path('/work/generated/amphibious.urdf')
    if fallback.is_file():
        return fallback.read_text()
    xacro_path = Path(get_package_share_directory('amphibious_description')) / 'urdf/amphibious.urdf.xacro'
    return subprocess.check_output(
        ['xacro', str(xacro_path), f'sensors:={sensors}', f'sensor_profile:={profile}', f'scale:={scale}'],
        text=True,
    )


def launch_setup(context):
    world = LaunchConfiguration('world').perform(context)
    urdf_arg = LaunchConfiguration('urdf').perform(context)
    sensors = LaunchConfiguration('sensors').perform(context)
    profile = LaunchConfiguration('sensor_profile').perform(context)
    scale = LaunchConfiguration('scale').perform(context)
    description = _resolve_urdf(urdf_arg, sensors, profile, scale)
    share = Path(get_package_share_directory('amphibious_gazebo'))
    return [
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v', '3', world], output='screen'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-g', '--gui-config', str(share / 'config/gui.config')],
            condition=IfCondition(LaunchConfiguration('gui')),
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(share / 'config/bridge.yaml'), 'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': description, 'use_sim_time': True}],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='/work/generated/land_test.sdf'),
        DeclareLaunchArgument('urdf', default_value=''),
        DeclareLaunchArgument('sensors', default_value='true'),
        DeclareLaunchArgument('sensor_profile', default_value='formal'),
        DeclareLaunchArgument('scale', default_value='1.0'),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
