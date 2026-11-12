from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share=get_package_share_directory('amphibious_navigation');params=share+'/config/navigation.yaml'
    programs=[('nav2_map_server','map_server'),('nav2_amcl','amcl'),('nav2_controller','controller_server'),('nav2_planner','planner_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator')]
    nodes=[Node(package=p,executable=n,name=n,parameters=[params]+([{'yaml_filename':share+'/maps/course_map.yaml'}] if n=='map_server' else []),remappings=[('cmd_vel','/cmd_vel/navigation')],output='screen') for p,n in programs]
    nodes.append(Node(package='pointcloud_to_laserscan',executable='pointcloud_to_laserscan_node',name='cloud_to_scan',parameters=[{'use_sim_time':True,'target_frame':'base_link','min_height':.15,'max_height':1.6,'angle_min':-3.14159265,'angle_max':3.14159265,'angle_increment':.0174533,'range_min':1.05,'range_max':18.}],remappings=[('cloud_in','/lidar/points'),('scan','/scan')]))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='navigation_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'node_names':[n for _,n in programs],'bond_timeout':0.0}],output='screen'))
    return LaunchDescription(nodes)
