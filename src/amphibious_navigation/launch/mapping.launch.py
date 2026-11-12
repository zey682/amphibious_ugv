from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share=get_package_share_directory('amphibious_navigation')
    return LaunchDescription([
        Node(package='pointcloud_to_laserscan',executable='pointcloud_to_laserscan_node',name='cloud_to_scan',parameters=[{'use_sim_time':True,'target_frame':'base_link','transform_tolerance':0.2,'min_height':0.15,'max_height':1.6,'angle_min':-3.14159265,'angle_max':3.14159265,'angle_increment':0.0174533,'scan_time':0.2,'range_min':1.05,'range_max':18.0,'use_inf':True}],remappings=[('cloud_in','/lidar/points'),('scan','/scan')]),
        Node(package='slam_toolbox',executable='async_slam_toolbox_node',name='slam_toolbox',parameters=[share+'/config/slam.yaml'],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='mapping_lifecycle_manager',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['slam_toolbox'],'bond_timeout':0.0}],output='screen')])
