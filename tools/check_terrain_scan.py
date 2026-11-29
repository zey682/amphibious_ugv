"""Independent synthetic slopes, occluded objects and real ROS message encoding checks."""
import argparse,json,math
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from amphibious_perception.terrain_scan import terrain_obstacles,rotation_matrix,TerrainScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from builtin_interfaces.msg import Time

p=argparse.ArgumentParser();p.add_argument('output');args=p.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=True);rng=np.random.default_rng(37)
x,y=np.meshgrid(np.arange(1.15,12,.07),np.arange(-4,4,.07));x=x.ravel();y=y.ravel();z=.12*x+.04*y+rng.normal(0,.003,len(x));ground=np.column_stack((x,y,z));filtered,stats=terrain_obstacles(ground)
checks={'inclined_ground':{'input':len(ground),'old_height_threshold_returns':int(((ground[:,2]>.30)&(ground[:,2]<1.8)).sum()),'retained_obstacle_points':len(filtered),'passed':len(filtered)==0}}
raised=ground.copy();raised[:,2]=.55;flat,_=terrain_obstacles(raised);checks['raised_flat_terrain']={'height_above_base_m':.55,'retained':len(flat),'passed':len(flat)==0}
wy,wheight=np.meshgrid(np.arange(-1,1,.035),np.arange(0,1.35,.025));wy=wy.ravel();wall=np.column_stack((5+rng.uniform(-.012,.012,len(wy)),wy,.6+.04*wy+wheight.ravel()));cloud=np.vstack((ground,wall));obstacles,wall_stats=terrain_obstacles(cloud);valid_wall=(abs(obstacles[:,0]-5)<.015)&(obstacles[:,2]-(.12*obstacles[:,0]+.04*obstacles[:,1])>.20);wall_count=int(valid_wall.sum());checks['vertical_wall_on_slope']={'wall_input_points':len(wall),'retained_high_wall_points':wall_count,'retained_total':len(obstacles),'passed':wall_count>1000}
# Remove the ground cell under a raised thin plate to model lidar occlusion.
plate=np.column_stack((rng.uniform(5.55,5.75,90),rng.uniform(.15,.35,90),rng.uniform(1.18,1.20,90)));cs=.55;cell=lambda a:np.floor((a[:,:2]+27)/cs).astype(int);plate_cell=cell(plate)[0];gcell=cell(ground);background=ground[np.any(gcell!=plate_cell,axis=1)];plate_out,_=terrain_obstacles(np.vstack((background,plate)));plate_retained=int(((plate_out[:,0]>5.54)&(plate_out[:,0]<5.76)&(plate_out[:,1]>.14)&(plate_out[:,1]<.36)&(plate_out[:,2]>1.17)).sum());checks['thin_plate_with_occluded_ground']={'plate_points':len(plate),'retained_plate_points':plate_retained,'passed':plate_retained==len(plate)}
isolated=np.column_stack((rng.uniform(4.02,4.08,20),rng.uniform(1.02,1.08,20),rng.uniform(.8,.89,20)));single,st=terrain_obstacles(isolated);checks['isolated_thin_obstacle']={'input':len(isolated),'retained':len(single),'fallback_points':st['isolated_thin_points'],'passed':len(single)==len(isolated)}
roll,pitch=.12,-.08;cr,sr,cp,sp=math.cos(roll/2),math.sin(roll/2),math.cos(pitch/2),math.sin(pitch/2);q=S(x=sr*cp,y=cr*sp,z=-sr*sp,w=cr*cp);rotation=rotation_matrix(q);translation=np.array([0,0,.92]);flat_level=ground.copy();flat_level[:,2]=-.03;raw_sensor=(flat_level-translation)@rotation;recovered=raw_sensor@rotation.T+translation;level_error=float(abs(recovered-flat_level).max());level_out,_=terrain_obstacles(recovered);old_unleveled=raw_sensor+translation;checks['timestamped_rigid_level_transform']={'roll_rad':roll,'pitch_rad':pitch,'reconstruction_max_error_m':level_error,'unleveled_old_threshold_returns':int((old_unleveled[:,2]>.30).sum()),'leveled_obstacles':len(level_out),'passed':level_error<1e-10 and len(level_out)==0}
# Exercise the actual sensor_msgs PointCloud2 reader and LaserScan publication.
class Publisher:
 def __init__(self):self.messages=[]
 def publish(self,message):self.messages.append(message)
header=Header();header.frame_id='lidar_link';header.stamp=Time(sec=5);sensor_cloud=(cloud-translation)@rotation;message=point_cloud2.create_cloud_xyz32(header,sensor_cloud.astype(np.float32));transform=TransformStamped();transform.transform.rotation.x=q.x;transform.transform.rotation.y=q.y;transform.transform.rotation.z=q.z;transform.transform.rotation.w=q.w;transform.transform.translation.z=.92
node=object.__new__(TerrainScan);node.pending=(1,message);node.processed=-1;node.last_stamp=None;node.waiting_tf=0;node.last_diagnostic=-1.;node.buffer=S(lookup_transform=lambda *a:transform);node.scan=Publisher();node.debug=Publisher();node.status=Publisher();node.get_clock=lambda:S(now=lambda:S(nanoseconds=5000000000));node.get_logger=lambda:S(error=lambda m:None);parameters={'target_frame':'base_stabilized','cell_size':.55,'min_height':.15,'max_height':2.,'ground_clearance':.18,'maximum_ground_slope':.35,'neighbor_steps':4,'range_min':1.05,'range_max':27.,'angle_samples':360};node.p=lambda name:parameters[name];node.process();scan=node.scan.messages[-1] if node.scan.messages else None;status=json.loads(node.status.messages[-1].data);checks['actual_ros_message_pipeline']={'state':status['state'],'scan_frame':scan.header.frame_id if scan else None,'preserved_stamp_s':scan.header.stamp.sec if scan else None,'bins':len(scan.ranges) if scan else 0,'finite_scan_bins':int(np.isfinite(scan.ranges).sum()) if scan else 0,'obstacle_points':status.get('obstacle_points'),'passed':bool(scan is not None and status['state']=='published' and scan.header.stamp.sec==5 and scan.header.frame_id=='base_stabilized' and len(scan.ranges)==360 and np.isfinite(scan.ranges).sum()>5)}
result={'passed':all(case['passed'] for case in checks.values()),'test_type':'Synthetic known-geometry and ROS message-format checks; not a scene-driving experiment','checks':checks,'parameters':parameters};(out/'ground_filter_check.json').write_text(json.dumps(result,indent=2))
fig,axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True);sample=cloud[::7];axes[0].scatter(sample[:,0],sample[:,2],s=2,c='gray',label='Known sloped terrain and wall');axes[1].scatter(obstacles[:,0],obstacles[:,2],s=2,c='red',label='Measured obstacle points retained')
for axis in axes:axis.set(xlabel='Gravity-level X (m)',ylabel='Gravity-level Z (m)');axis.grid(alpha=.3);axis.legend()
fig.suptitle('Synthetic point cloud check: slope is terrain; raised wall is obstacle');fig.savefig(out/'synthetic_ground_filter.png',dpi=180);plt.close(fig);print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)
