"""Online SLAM and Nav2 for the connected land/river/city reconnaissance task."""
from datetime import datetime, timezone, timedelta
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    nav=Path(get_package_share_directory('amphibious_navigation'))
    gazebo=Path(get_package_share_directory('amphibious_gazebo'))
    params=str(nav/'config/mission_navigation.yaml')
    nodes=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/'launch/simulation.launch.py')),condition=IfCondition(LaunchConfiguration('simulation')),launch_arguments={'world':LaunchConfiguration('world'),'gui':LaunchConfiguration('gui')}.items()),
        Node(package='amphibious_perception',executable='terrain_scan',name='terrain_scan',parameters=[{'use_sim_time':True,'target_frame':'base_stabilized','cell_size':.55,'min_height':.15,'max_height':2.,'ground_clearance':.18,'maximum_ground_slope':.35,'neighbor_steps':4,'range_min':1.05,'range_max':27.}],output='screen'),
        Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=[str(nav/'config/mission_slam.yaml')],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='mission_mapping_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['slam_toolbox'],'bond_timeout':0.}],output='screen')]
    programs=[('nav2_controller','controller_server'),('nav2_planner','planner_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator')]
    for package,executable in programs:
        nodes.append(Node(package=package,executable=executable,name=executable,parameters=[params],remappings=[('cmd_vel','/cmd_vel/navigation')],output='screen'))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='mission_navigation_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'node_names':[name for _,name in programs],'bond_timeout':0.}],output='screen'))
    nodes.append(Node(package='amphibious_perception',executable='cone_detector',parameters=[{'use_sim_time':True,'output':LaunchConfiguration('output').perform(context)+'/锥桶检测'}],output='screen'))
    nodes.append(Node(package='amphibious_perception',executable='obstacle_detector',parameters=[{'use_sim_time':True,'output':LaunchConfiguration('output').perform(context)}],output='screen'))
    nodes.append(Node(package='amphibious_navigation',executable='recon_mission',parameters=[{'use_sim_time':True,'manifest':LaunchConfiguration('manifest').perform(context),'output':LaunchConfiguration('output').perform(context),'autostart':LaunchConfiguration('autostart').perform(context).lower()=='true','final_world_x':float(LaunchConfiguration('final_world_x').perform(context)),'require_camera':LaunchConfiguration('require_camera').perform(context).lower()=='true'}],output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('world',default_value='/work/generated/mission.sdf'),DeclareLaunchArgument('manifest',default_value='/work/generated/mission_scene_manifest.json'),DeclareLaunchArgument('output',default_value='/evidence/06_连续任务/数据/任务_'+datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')),DeclareLaunchArgument('simulation',default_value='true'),DeclareLaunchArgument('gui',default_value='true'),DeclareLaunchArgument('autostart',default_value='false'),DeclareLaunchArgument('require_camera',default_value='true'),DeclareLaunchArgument('final_world_x',default_value='64.0'),OpaqueFunction(function=setup)])
