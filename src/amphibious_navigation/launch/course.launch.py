from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def setup(context):
    mode=LaunchConfiguration('mode').perform(context);output=LaunchConfiguration('output').perform(context)
    if mode not in ['baseline','vision','vision_off']:raise ValueError('mode must be baseline, vision, or vision_off')
    if Path(output,'telemetry.csv').exists():raise RuntimeError('Choose a new output directory; telemetry already exists')
    nav=Path(get_package_share_directory('amphibious_navigation'));gz=Path(get_package_share_directory('amphibious_gazebo'))
    world='/work/generated/course.sdf' if mode=='baseline' else '/work/generated/cone_course.sdf'
    nodes=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/simulation.launch.py')),launch_arguments={'world':world}.items()),IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch'/('mapping.launch.py' if mode=='baseline' else 'navigation.launch.py'))))]
    if mode!='baseline':
        nodes.extend([Node(package='amphibious_perception',executable='cone_detector',parameters=[{'use_sim_time':True,'output':output,'enabled':mode=='vision'}]),Node(package='amphibious_perception',executable='avoidance_task',parameters=[{'use_sim_time':True,'output':output}])])
    nodes.append(Node(package='amphibious_perception',executable='line_follower',parameters=[{'use_sim_time':True,'output':output,'localization_source':'slam_toolbox' if mode=='baseline' else 'AMCL'}]))
    return nodes

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='baseline'),DeclareLaunchArgument('output',default_value='/evidence/09_集成与提交/数据/集成运行'),OpaqueFunction(function=setup)])
