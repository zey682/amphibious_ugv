"""Camera inspection-line lap and online SLAM in the same reconnaissance city."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
 nav=Path(get_package_share_directory('amphibious_navigation'));gazebo=Path(get_package_share_directory('amphibious_gazebo'))
 return LaunchDescription([DeclareLaunchArgument('output',default_value='/evidence/07_城区巡线返回/数据/自主巡线'),IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/'launch/simulation.launch.py')),launch_arguments={'world':'/work/generated/patrol.sdf'}.items()),Node(package='amphibious_perception',executable='terrain_scan',parameters=[{'use_sim_time':True}]),Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=[str(nav/'config/mission_slam.yaml')],output='screen'),Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='patrol_mapping_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['slam_toolbox'],'bond_timeout':0.}]),Node(package='amphibious_perception',executable='line_follower',parameters=[{'use_sim_time':True,'speed':.30,'lookahead':1.10,'output':LaunchConfiguration('output'),'localization_source':'GNSS/IMU odometry','completion_frame':'odom'}],output='screen')])
