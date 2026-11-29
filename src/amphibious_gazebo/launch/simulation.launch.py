from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def launch_setup(context):
    world=LaunchConfiguration('world').perform(context)
    description=Path('/work/generated/amphibious.urdf').read_text()
    share=Path(get_package_share_directory('amphibious_gazebo'))
    return [ExecuteProcess(cmd=['gz','sim','-s','-r','-v','3',world],output='screen'),
            ExecuteProcess(cmd=['gz','sim','-g','--gui-config',str(share/'config/gui.config')],condition=IfCondition(LaunchConfiguration('gui')),output='screen'),
            Node(package='ros_gz_bridge',executable='parameter_bridge',parameters=[{'config_file':str(share/'config/bridge.yaml'),'use_sim_time':True}],output='screen'),
            Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':description,'use_sim_time':True}],output='screen'),
            Node(package='amphibious_control',executable='odom_estimator',parameters=[{'use_sim_time':True}],output='screen'),
            Node(package='amphibious_control',executable='water_actuator',parameters=[{'use_sim_time':True}],output='screen'),
            Node(package='amphibious_control',executable='control_manager',parameters=[{'use_sim_time':True}],output='screen')]
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('world',default_value='/work/generated/land_test.sdf'),DeclareLaunchArgument('gui',default_value='true'),OpaqueFunction(function=launch_setup)])
