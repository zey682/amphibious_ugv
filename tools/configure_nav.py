import yaml
from pathlib import Path
base=yaml.safe_load(Path('/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml').read_text())
keep=['amcl','bt_navigator','controller_server','local_costmap','global_costmap','planner_server','behavior_server']
d={k:base[k] for k in keep}
for key,value in d.items():
 params=value[key]['ros__parameters'] if key.endswith('costmap') else value['ros__parameters'];params['use_sim_time']=True;params['enable_stamped_cmd_vel']=False
amcl=d['amcl']['ros__parameters'];amcl.update(base_frame_id='base_link',set_initial_pose=True,initial_pose={'x':0.0,'y':0.0,'z':0.0,'yaw':0.0},max_particles=1000)
c=d['controller_server']['ros__parameters'];c['controller_frequency']=10.;c['costmap_update_timeout']=1.;c['progress_checker']['movement_time_allowance']=25.;c['progress_checker']['required_movement_radius']=.15
c['FollowPath']={'plugin':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController','desired_linear_vel':.35,'lookahead_dist':1.0,'min_lookahead_dist':.6,'max_lookahead_dist':1.5,'use_velocity_scaled_lookahead_dist':False,'rotate_to_heading_angular_vel':.45,'transform_tolerance':.3,'use_collision_detection':True,'max_allowed_time_to_collision_up_to_carrot':1.2,'use_regulated_linear_velocity_scaling':True,'regulated_linear_scaling_min_radius':1.5,'regulated_linear_scaling_min_speed':.12,'use_cost_regulated_linear_velocity_scaling':True,'use_rotate_to_heading':True,'rotate_to_heading_min_angle':.6,'max_angular_accel':1.0,'allow_reversing':False,'min_approach_linear_velocity':.08,'approach_velocity_scaling_dist':.8}
for key in ['local_costmap','global_costmap']:
 p=d[key][key]['ros__parameters'];p.pop('robot_radius',None);p.pop('voxel_layer',None)
 p.update(footprint='[[0.80,0.59],[0.80,-0.59],[-0.80,-0.59],[-0.80,0.59]]',footprint_padding=.05,transform_tolerance=.3,plugins=['static_layer','obstacle_layer','inflation_layer'],update_frequency=5.,publish_frequency=2.)
 if key=='local_costmap':p.update(width=7,height=7)
 p['static_layer']={'plugin':'nav2_costmap_2d::StaticLayer','map_subscribe_transient_local':True}
 p['obstacle_layer']={'plugin':'nav2_costmap_2d::ObstacleLayer','enabled':True,'observation_sources':'cone','cone':{'topic':'/vision/cone_points','data_type':'PointCloud2','marking':True,'clearing':False,'obstacle_max_range':8.,'obstacle_min_range':.1,'min_obstacle_height':.05,'max_obstacle_height':1.5,'observation_persistence':1.0,'expected_update_rate':0.}}
 p['inflation_layer']={'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':1.3,'cost_scaling_factor':2.5}
d['planner_server']['ros__parameters']['GridBased']['tolerance']=.2
d['map_server']={'ros__parameters':{'use_sim_time':True,'yaml_filename':'/evidence/06_记录与建图/数据/course_map_clean.yaml'}}
Path('/work/src/amphibious_navigation/config/navigation.yaml').write_text(yaml.safe_dump(d,sort_keys=False))
