"""Offline evaluation of recorded mission physics, moving obstacles and vision interfaces.

No ROS publishers, actions or services are created. All truth is used only for
post-run comparison. Raw CSV/MCAP files are never rewritten.
"""
import argparse,bisect,csv,hashlib,json,math,zlib,io
from functools import lru_cache
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer
from sensor_msgs_py import point_cloud2
from mission_geometry import pose_matrix,urdf_primitives,sdf_obstacles,union_gap,projection_distance


def sha256(path):
    digest=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):digest.update(chunk)
    return digest.hexdigest()


def jsonl(path):
    if not path.exists():return []
    output=[]
    for line in path.read_text().splitlines():
        try:output.append(json.loads(line))
        except json.JSONDecodeError:pass
    return output


def stamp(message):return message.header.stamp.sec+message.header.stamp.nanosec*1e-9


def quaternion_matrix(transform):
    q=transform.transform.rotation;x,y,z,w=q.x,q.y,q.z,q.w;m=np.eye(4);m[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];p=transform.transform.translation;m[:3,3]=[p.x,p.y,p.z];return m


def point_distances(points,shapes):
    best=np.full(len(points),np.inf)
    for shape in shapes:
        local=(points-np.asarray(shape.c))@np.asarray(shape.r).reshape(3,3)
        if shape.kind=='box':distance=np.linalg.norm(np.maximum(abs(local)-np.asarray(shape.h),0),axis=1)
        else:distance=np.hypot(np.maximum(np.hypot(local[:,0],local[:,1])-shape.radius,0),np.maximum(abs(local[:,2])-shape.half_length,0))
        best=np.minimum(best,distance)
    return best



def horizontal_point_distances(points,shapes):
    best=np.full(len(points),np.inf)
    for shape in shapes:
        r=shape.r;dx,dy=points[:,0]-shape.c[0],points[:,1]-shape.c[1]
        if shape.kind=='cylinder' and abs(r[8])>1-1e-12:
            distance=np.maximum(np.hypot(dx,dy)-shape.radius,0)
        elif shape.kind=='cylinder' and abs(r[8])<1e-12:
            ax,ay=r[2],r[5];along=dx*ax+dy*ay;across=-dx*ay+dy*ax;distance=np.hypot(np.maximum(abs(along)-shape.half_length,0),np.maximum(abs(across)-shape.radius,0))
        else:
            class Point:
                def __init__(self,x,y):self.c=(float(x),float(y),0)
                def support(self,d):return self.c[:2]
            distance=np.array([projection_distance(shape,Point(x,y))[0] for x,y in points[:,:2]])
        best=np.minimum(best,distance)
    return best


def extract_bag(bag,cache_seconds):
    reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={item.name:item.type for item in reader.get_all_topics_and_types()};wanted=[t for t in types if t in ['/clock','/tf','/tf_static','/ground_truth/odom','/vision/obstacle_points','/vision/obstacle_status','/vision/cone_points','/vision/detection_status','/global_costmap/costmap','/plan','/cmd_vel/navigation','/cmd_vel','/actuators/status','/perception/terrain_scan_status'] or (t.startswith('/obstacles/') and (t.endswith('/state') or t.endswith('/contacts')))]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted));classes={t:get_message(types[t]) for t in wanted};buffer=Buffer(cache_time=Duration(seconds=cache_seconds));data={'states':{},'contacts':[],'contact_message_counts':{t:0 for t in wanted if t.endswith('/contacts')},'clouds':[],'vision_status':[],'costmaps':[],'plans':[],'commands':[],'actuators':[],'terrain':[],'truth_header_window_s':None,'topic_counts':{t:0 for t in wanted}};clock=0.
    while reader.has_next():
        topic,serialized,record=reader.read_next();message=deserialize_message(serialized,classes[topic]);data['topic_counts'][topic]+=1
        if topic=='/clock':clock=message.clock.sec+message.clock.nanosec*1e-9;continue
        if topic=='/ground_truth/odom':
            t=stamp(message)
            if data['truth_header_window_s'] is None:data['truth_header_window_s']=[t,t]
            else:data['truth_header_window_s'][1]=t
            continue
        if topic in ['/tf','/tf_static']:
            for transform in message.transforms:
                if topic=='/tf_static':buffer.set_transform_static(transform,'recorded_bag')
                else:buffer.set_transform(transform,'recorded_bag')
            continue
        if topic.endswith('/contacts'):
            data['contact_message_counts'][topic]+=1
            for contact in message.contacts:
                if 'amphibious' in contact.collision1.name+contact.collision2.name:data['contacts'].append({'t':stamp(message) or clock,'topic':topic,'collision1':contact.collision1.name,'collision2':contact.collision2.name,'depths_m':list(contact.depths)})
        elif topic.endswith('/state') and topic.startswith('/obstacles/'):
            entry=json.loads(message.data);data['states'].setdefault(entry['model'],[]).append(entry)
        elif topic in ['/vision/obstacle_status','/vision/detection_status']:data['vision_status'].append({'source_topic':topic,**json.loads(message.data)})
        elif topic=='/actuators/status':data['actuators'].append(json.loads(message.data))
        elif topic=='/perception/terrain_scan_status':data['terrain'].append(json.loads(message.data))
        elif topic in ['/vision/obstacle_points','/vision/cone_points']:
            if message.width*message.height:
                points=point_cloud2.read_points_numpy(message,field_names=('x','y','z'),skip_nans=True).reshape(-1,3).astype(np.float64);data['clouds'].append({'t':stamp(message),'frame':message.header.frame_id,'points':points,'topic':topic})
        elif topic=='/global_costmap/costmap':
            info=message.info;q=info.origin.orientation;angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));data['costmaps'].append({'t':stamp(message),'frame':message.header.frame_id,'width':info.width,'height':info.height,'resolution':info.resolution,'origin':[info.origin.position.x,info.origin.position.y,angle],'compressed':zlib.compress(bytes(np.asarray(message.data,dtype=np.int8)),1)})
        elif topic=='/plan':data['plans'].append({'t':stamp(message),'frame':message.header.frame_id,'points':[[p.pose.position.x,p.pose.position.y] for p in message.poses]})
        elif topic in ['/cmd_vel/navigation','/cmd_vel']:data['commands'].append({'t':clock if clock else record/1e9,'topic':topic,'v':message.linear.x,'r':message.angular.z})
    return data,buffer


def main():
    parser=argparse.ArgumentParser();parser.add_argument('trial');parser.add_argument('--output');parser.add_argument('--city-start-x',type=float,default=32.);parser.add_argument('--refresh-input-snapshots',action='store_true',help='Explicitly replace frozen CSV/event/path inputs from the source trial');args=parser.parse_args();trial=Path(args.trial);output=Path(args.output) if args.output else trial/'评价';output.mkdir(parents=True,exist_ok=True);bag=trial/'bag'
    if not (bag/'metadata.yaml').exists():raise RuntimeError('Close recording before evaluation; metadata.yaml is required')
    snapshots={};snapshot_dir=output/'input_snapshots';snapshot_dir.mkdir(exist_ok=True)
    for name in ['telemetry.csv','mission_events.jsonl','mission_path.json']:
        snapshot=snapshot_dir/name
        if args.refresh_input_snapshots or not snapshot.exists():snapshot.write_bytes((trial/name).read_bytes())
        raw=snapshot.read_bytes();snapshots[name]={'path':str(snapshot),'sha256':hashlib.sha256(raw).hexdigest(),'source':str(trial/name)}
    rows=list(csv.DictReader(io.StringIO((snapshot_dir/'telemetry.csv').read_text())));keys=['t','x','y','z','yaw','u','v','r','roll','pitch','cmd_v','cmd_w','submerged_fraction','buoyancy_n'];full={k:np.asarray([float(row.get(k,'nan')) for row in rows]) for k in keys};events=jsonl(snapshot_dir/'mission_events.jsonl');aligned=[e['t'] for e in events if e.get('event')=='route_aligned'];terminal=[e for e in events if e.get('event') in ['complete','failed']];start=aligned[0] if aligned else float(full['t'][0]);end=min(float(full['t'][-1]),terminal[0]['t']+2) if terminal else float(full['t'][-1]);mask=(full['t']>=start)&(full['t']<=end);values={key:value[mask] for key,value in full.items()};times=values['t'];elapsed=times-times[0];manifest=json.loads((trial/'mission_scene_manifest.json').read_text());navigation=json.loads((snapshot_dir/'mission_path.json').read_text());vehicle,mass=urdf_primitives(trial/'amphibious.urdf');obstacles=sdf_obstacles(trial/'mission.sdf');print('Reading recorded messages and TF...',flush=True);data,buffer=extract_bag(bag,max(500.,float(full['t'][-1]-full['t'][0]+30)));print('Read bag; evaluating exact projected primitives...',flush=True)
    if data['truth_header_window_s'] is not None:
        start=max(start,data['truth_header_window_s'][0]);end=min(end,data['truth_header_window_s'][1])
        mask=(full['t']>=start-1e-9)&(full['t']<=end+1e-9);values={key:value[mask] for key,value in full.items()};times=values['t'];elapsed=times-times[0]

    interpolation={};state_coverage={}
    for name,obstacle in obstacles.items():
        if obstacle['dynamic']:
            states=sorted(data['states'].get(name,[]),key=lambda e:e['sim_time_s'])
            if not states:raise ValueError('Missing actual dynamic obstacle state: '+name)
            array=np.array([[e['sim_time_s'],*e['world_position_m'],*e['rpy_rad']] for e in states]);array=array[np.r_[True,np.diff(array[:,0])>0]];array[:,4:]=np.unwrap(array[:,4:],axis=0);interpolation[name]=array;state_coverage[name]=[float(array[0,0]),float(array[-1,0])]
    def object_parent(name,t):
        if name not in interpolation:return obstacles[name]['initial']
        array=interpolation[name]
        if t<array[0,0] or t>array[-1,0]:return None
        return pose_matrix([float(np.interp(t,array[:,0],array[:,i])) for i in range(1,7)])
    truth_columns={key:np.unwrap(full[key]) if key in ['roll','pitch','yaw'] else full[key] for key in ['x','y','z','roll','pitch','yaw']}
    def truth_parent(t):return pose_matrix([float(np.interp(t,full['t'],truth_columns[key])) for key in ['x','y','z','roll','pitch','yaw']])
    gaps={name:np.full(len(times),np.nan) for name in obstacles};minimum={name:{'gap_m':float('inf')} for name in obstacles};projected_intersections={name:0 for name in obstacles}
    for index,t in enumerate(times):
        parent=pose_matrix([values[key][index] for key in ['x','y','z','roll','pitch','yaw']]);car=[shape.world(parent) for shape in vehicle]
        for name,obstacle in obstacles.items():
            parent=object_parent(name,t)
            if parent is None:continue
            other=[shape.world(parent) for shape in obstacle['shapes']];gap,nearest,overlap=union_gap(car,other)
            if math.isfinite(gap):gaps[name][index]=gap
            if overlap:projected_intersections[name]+=1
            if gap<minimum[name]['gap_m']:minimum[name]={'gap_m':gap,'t_s':float(t),'vehicle_xy_m':[float(values['x'][index]),float(values['y'][index])],'object_xyz_m':parent[:3,3].tolist(),'closest_collision_pair':nearest,'projected_intersection':overlap}
        if index%2500==0:print('Geometry samples',index,'/',len(times),flush=True)
    with (output/'dynamic_clearance.csv').open('w') as stream:
        writer=csv.writer(stream);writer.writerow(['t_s','elapsed_s','world_x_m','world_y_m',*[name+'_gap_m' for name in obstacles]]);writer.writerows(zip(times,elapsed,values['x'],values['y'],*[gaps[name] for name in obstacles]))
    publisher_file=trial/'contact_publishers.json';publisher=json.loads(publisher_file.read_text()) if publisher_file.exists() else None
    for name in minimum:
        if not math.isfinite(minimum[name]['gap_m']):minimum[name]['gap_m']=None
        minimum[name]['evaluated_finite_samples']=int(np.isfinite(gaps[name]).sum());minimum[name]['projected_intersection_samples']=projected_intersections[name];minimum[name]['contact_message_count']=sum(count for topic,count in data['contact_message_counts'].items() if '/'+name+'/' in topic);minimum[name]['vehicle_contact_records']=[e for e in data['contacts'] if '/'+name+'/' in e['topic']];minimum[name]['publisher_verified']=next((p['publisher_verified'] for p in publisher.get('probes',[]) if p.get('model')==name),None) if publisher else None
    water=manifest['water']['bounds'];zone=np.where(values['x']>=args.city_start_x,'city',np.where((values['x']>=water[0])&(values['x']<=water[1]),'water','offroad'));zone_statistics={}
    for name in ['offroad','water','city']:
        selected=zone==name
        if selected.any():zone_statistics[name]={'samples':int(selected.sum()),'sample_duration_s':float(np.diff(times,append=times[-1])[selected].sum()),'maximum_abs_u_m_s':float(abs(values['u'][selected]).max()),'maximum_abs_v_m_s':float(abs(values['v'][selected]).max()),'maximum_abs_r_rad_s':float(abs(values['r'][selected]).max()),'maximum_abs_roll_deg':float(np.degrees(abs(values['roll'][selected])).max()),'maximum_abs_pitch_deg':float(np.degrees(abs(values['pitch'][selected])).max()),'maximum_abs_command_v_m_s':float(abs(values['cmd_v'][selected]).max())}
    final_goal=navigation['world_waypoints'][-1];terminal_time=terminal[0]['t'] if terminal else float(times[-1]);complete_xy=[float(np.interp(terminal_time,full['t'],full[key])) for key in ['x','y']];final_xy=[float(values[key][-1]) for key in ['x','y']]
    # Cross-check actual RGB-D points against actual object geometry in world.
    # Navigation cost checks use recorded TF, not truth-derived coordinates.
    costmaps=data['costmaps'];cost_times=[e['t'] for e in costmaps]
    @lru_cache(maxsize=8)
    def grid(index):m=costmaps[index];return np.frombuffer(zlib.decompress(m['compressed']),np.int8).reshape(m['height'],m['width'])
    def cost_cells(points,index):
        m=costmaps[index];x0,y0,angle=m['origin'];c,s=math.cos(angle),math.sin(angle);dx,dy=points[:,0]-x0,points[:,1]-y0;ix=np.floor((c*dx+s*dy)/m['resolution']).astype(int);iy=np.floor((-s*dx+c*dy)/m['resolution']).astype(int);valid=(ix>=0)&(ix<m['width'])&(iy>=0)&(iy<m['height']);cost=np.full(len(points),-999,dtype=int);cost[valid]=grid(index)[iy[valid],ix[valid]];return cost
    spatial_plots=set();vision_rows=[];vision_by_object={name:[] for name in obstacles};tx,ty,angle=navigation.get('world_to_navigation_xyyaw',navigation.get('world_to_map_xyyaw'));c,s=math.cos(angle),math.sin(angle)
    for cloud in data['clouds']:
        t=cloud['t']
        if not times[0]<=t<=times[-1]:continue
        points=cloud['points'];entry={'t_s':t,'source_topic':cloud['topic'],'cloud_points':len(points),'frame':cloud['frame'],'associations':{}}
        try:
            transform=quaternion_matrix(buffer.lookup_transform('base_link',cloud['frame'],Time(seconds=t)));world=points@transform[:3,:3].T+transform[:3,3];truth=truth_parent(t);world=world@truth[:3,:3].T+truth[:3,3]
            odom=quaternion_matrix(buffer.lookup_transform('odom',cloud['frame'],Time(seconds=t)));navigation_points=points@odom[:3,:3].T+odom[:3,3];dx,dy=navigation_points[:,0]-tx,navigation_points[:,1]-ty;estimated_world=navigation_points.copy();estimated_world[:,0]=c*dx+s*dy;estimated_world[:,1]=-s*dx+c*dy
            for name,obstacle in obstacles.items():
                parent=object_parent(name,t)
                if parent is None:continue
                shapes=[shape.world(parent) for shape in obstacle['shapes']];distance=point_distances(world,shapes);estimated_distance=horizontal_point_distances(estimated_world,shapes);match=distance<=.12;count=int(match.sum());association={'truth_geometry_min_distance_m':float(distance.min()),'truth_geometry_points_within_0p12m':count,'estimated_world_xy_min_distance_m':float(estimated_distance.min()),'estimated_world_xy_points_within_0p20m':int((estimated_distance<=.20).sum()),'matched':count>=8,'vehicle_truth_xy_m':truth[:2,3].tolist(),'object_truth_xyz_m':parent[:3,3].tolist()}
                if association['matched']:
                    association['vehicle_world_x_before_object']=bool(truth[0,3]<=parent[0,3]);index=bisect.bisect_left(cost_times,t)
                    if index<len(costmaps) and costmaps[index]['t']-t<=1.0:
                        if costmaps[index]['frame']=='odom':projected=navigation_points
                        else:
                            transform=quaternion_matrix(buffer.lookup_transform(costmaps[index]['frame'],cloud['frame'],Time(seconds=t)));projected=points@transform[:3,:3].T+transform[:3,3]
                        costs=cost_cells(projected[match],index);association.update(costmap_stamp_s=costmaps[index]['t'],costmap_frame=costmaps[index]['frame'],matching_points_in_occupied_cells=int((costs>=99).sum()),matching_points_max_display_cost=int(costs.max()))
                        m=costmaps[index];mx,my=np.median(projected[match,:2],axis=0);ox,oy,origin_yaw=m['origin'];cc,ss=math.cos(origin_yaw),math.sin(origin_yaw);center_i=int((cc*(mx-ox)+ss*(my-oy))/m['resolution']);center_j=int((-ss*(mx-ox)+cc*(my-oy))/m['resolution']);radius=math.ceil(3./m['resolution']);i0,i1=max(0,center_i-radius),min(m['width'],center_i+radius+1);j0,j1=max(0,center_j-radius),min(m['height'],center_j+radius+1);region=grid(index)[j0:j1,i0:i1];gradient=region[(region>0)&(region<99)];association['nearby_inflation_gradient_cells']=int(len(gradient));association['nearby_inflation_display_cost_range']=[int(gradient.min()),int(gradient.max())] if len(gradient) else None
                        if name not in spatial_plots and (costs>=99).any() and region.size:
                            from matplotlib.transforms import Affine2D
                            fig,axis=plt.subplots(figsize=(8,7),constrained_layout=True);extent=[i0*m['resolution'],i1*m['resolution'],j0*m['resolution'],j1*m['resolution']];affine=Affine2D().rotate(origin_yaw).translate(ox,oy)+axis.transData;image=axis.imshow(region,origin='lower',extent=extent,transform=affine,vmin=-1,vmax=100,cmap='viridis',interpolation='nearest');axis.scatter(projected[match,0],projected[match,1],s=7,color='magenta',label='Matching measured RGB-D points')
                            corners=np.array([[extent[0],extent[2]],[extent[1],extent[2]],[extent[1],extent[3]],[extent[0],extent[3]]])@np.array([[cc,ss],[-ss,cc]])+np.array([ox,oy]);axis.set_xlim(corners[:,0].min(),corners[:,0].max());axis.set_ylim(corners[:,1].min(),corners[:,1].max());axis.set(xlabel=m['frame']+' X (m)',ylabel=m['frame']+' Y (m)',aspect='equal',title='Recorded costmap and RGB-D geometry match: '+name);axis.legend(fontsize=8);fig.colorbar(image,ax=axis,label='Occupancy display value');fig.savefig(output/('costmap_'+name+'.png'),dpi=200);fig.savefig(output/('costmap_'+name+'.pdf'));plt.close(fig);np.save(output/('costmap_'+name+'.npy'),region);spatial_plots.add(name)
                    vision_by_object[name].append({'t_s':t,'source_topic':cloud['topic'],**association})
                entry['associations'][name]=association
        except Exception as error:entry['transform_error']=str(error)
        vision_rows.append(entry)
    (output/'visual_point_associations.json').write_text(json.dumps(vision_rows,indent=2))
    vision_evidence={};timeline=[]
    for name,matches in vision_by_object.items():
        occupied=[e for e in matches if e.get('matching_points_in_occupied_cells',0)>0];first=matches[0] if matches else None;marked=occupied[0] if occupied else None;after=marked['costmap_stamp_s'] if marked else first['t_s'] if first else None;plan=next((e for e in data['plans'] if after is not None and e['t']>=after and len(e['points'])>1),None);command_after=plan['t'] if plan else after;command=next((e for e in data['commands'] if e['topic']=='/cmd_vel/navigation' and command_after is not None and e['t']>command_after+1e-9 and abs(e['v'])+abs(e['r'])>.01),None)
        vision_evidence[name]={'matched_visual_cloud_frames':len(set(round(e['t_s'],9) for e in matches)),'matched_cloud_messages':len(matches),'matched_source_topics':sorted(set(e['source_topic'] for e in matches)),'first_matching_cloud':first,'first_matching_occupied_costmap':marked,'next_plan_message':{'t_s':plan['t'],'frame':plan['frame'],'poses':len(plan['points'])} if plan else None,'next_nonzero_nav_command':command,'exclusive_camera_causality_proven':False,'interpretation':'Geometric association is offline evaluation. A matching camera cloud, occupied cell, later plan and command demonstrate observed interfaces, not exclusive attribution; lidar is also active.'}
        if first:timeline.append({'object':name,'event':'matched_RGBD_cloud','t_s':first['t_s']})
        if marked:timeline.append({'object':name,'event':'matching_costmap_occupied','t_s':marked['costmap_stamp_s']})
        if plan:timeline.append({'object':name,'event':'later_Nav2_plan','t_s':plan['t']})
        if command:timeline.append({'object':name,'event':'later_Nav2_command','t_s':command['t']})
    (output/'perception_navigation_evidence.json').write_text(json.dumps({'objects':vision_evidence,'timeline':sorted(timeline,key=lambda e:e['t_s']),'actual_topic_counts':data['topic_counts'],'detector_status_messages':data['vision_status']},indent=2))
    summary={'state':terminal[0]['event'] if terminal else 'no_terminal_event','navigation_frame_observed_in_plans':sorted(set(plan['frame'] for plan in data['plans'])),'active_window_s':[float(times[0]),float(times[-1])],'window_reason':'Begin at recorded route_aligned; end at the minimum of terminal+2s, captured CSV end and last truth header actually stored in the closed bag. Preserve raw startup odometry-differencing transient and later idle rows in the immutable input snapshot.', 'bag_truth_header_window_s':data['truth_header_window_s'],'captured_input_snapshots':snapshots,'raw_first_row':rows[0],'active_samples':len(times),'mission_elapsed_s':terminal_time-start,'actual_distance_m':float(np.hypot(np.diff(values['x']),np.diff(values['y'])).sum()),'vehicle_collision_count':len(vehicle),'vehicle_actual_mass_kg':mass,'goal_world_xy_m':final_goal,'truth_xy_at_terminal_m':complete_xy,'truth_goal_error_at_terminal_m':math.dist(complete_xy,final_goal),'truth_final_xy_m':final_xy,'truth_final_goal_error_m':math.dist(final_xy,final_goal),'zone_statistics':zone_statistics,'obstacle_minimum_gaps':minimum,'dynamic_state_coverage_s':state_coverage,'vehicle_contact_records':data['contacts'],'visual_geometry_match_counts':{name:len(set(round(e['t_s'],9) for e in matches)) for name,matches in vision_by_object.items()},'geometry_method':'Analytic support functions of actual 3D box/cylinder collisions projected horizontally; GJK convex distance and minimum over the union. Exact primitive support, numerical convergence tolerance. Full recorded vehicle and object RPY; analytic vertical-interval overlap gate. Nonnegative projection gap is not a 3D contact force or penetration depth.','geometry_limits':'Evaluated at recorded vehicle samples; dynamic log positions and unwrapped RPY are linearly interpolated only inside recorded state coverage. Projection overlap plus vertical interval overlap is conservative and does not alone prove a 3D collision. Contact messages are independent.','input_sha256':{},'evaluation_source_sha256':{str(Path(__file__).name):sha256(__file__), 'mission_geometry.py':sha256(Path(__file__).with_name('mission_geometry.py'))}}
    for path in [trial/'telemetry.csv',trial/'amphibious.urdf',trial/'mission.sdf',trial/'mission_scene_manifest.json',trial/'mission_events.jsonl',trial/'mission_path.json',bag/'metadata.yaml',*sorted(bag.glob('*.mcap')),*([publisher_file] if publisher_file.exists() else [])]:summary['input_sha256'][str(path)]=snapshots[path.name]['sha256'] if path.parent==trial and path.name in snapshots else sha256(path)
    (output/'mission_evaluation.json').write_text(json.dumps(summary,indent=2));print('Metrics ready; plotting...',flush=True)
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.3,'savefig.dpi':200})
    def save(fig,name):
        for extension in ['png','pdf']:fig.savefig(output/(name+'.'+extension),bbox_inches='tight')
        plt.close(fig)
    fig,axes=plt.subplots(4,2,figsize=(12,12),constrained_layout=True)
    for axis,key,label in zip(axes.flat,['x','y','u','v','r','yaw','z','cmd_v'],['World X (m)','World Y (m)','Body longitudinal speed (m/s)','Body lateral speed (m/s)','Yaw rate (rad/s)','Yaw (rad)','Base height (m)','Command longitudinal speed (m/s)']):axis.plot(elapsed,values[key],lw=1.1);axis.set(xlabel='Elapsed mission time (s)',ylabel=label)
    save(fig,'motion_curves')
    fig,axes=plt.subplots(4,1,figsize=(11,10),sharex=True,constrained_layout=True);axes[0].plot(elapsed,values['z']);axes[0].set_ylabel('Base height (m)');axes[1].plot(elapsed,np.degrees(values['roll']),label='Roll');axes[1].plot(elapsed,np.degrees(values['pitch']),label='Pitch');axes[1].set_ylabel('Attitude (deg)');axes[1].legend();axes[2].plot(elapsed,values['buoyancy_n']);axes[2].axhline(mass*9.81,color='black',ls='--',label='Actual vehicle weight');axes[2].set_ylabel('Buoyancy (N)');axes[2].legend();axes[3].plot(elapsed,values['submerged_fraction']);axes[3].set(xlabel='Elapsed mission time (s)',ylabel='Submerged volume fraction');save(fig,'attitude_and_buoyancy')
    fig,axis=plt.subplots(figsize=(13,3.2),constrained_layout=True);axis.axvspan(-20,water[0],color='green',alpha=.06,label='Offroad / shore');axis.axvspan(water[0],water[1],color='royalblue',alpha=.08,label='Water region');axis.axvspan(args.city_start_x,70,color='orange',alpha=.06,label='City');route=np.asarray(manifest['mission_waypoints_world']);axis.plot(route[:,0],route[:,1],'--',color='gray',label='Design route')
    for name,color in [('offroad','forestgreen'),('water','royalblue'),('city','darkorange')]:selection=zone==name;axis.scatter(values['x'][selection],values['y'][selection],s=2,c=color,label='Actual '+name)
    for name,result in minimum.items():
        if 'object_xyz_m' in result:axis.scatter(*result['object_xyz_m'][:2],s=45,marker='x',label=name+' at closest approach')
    axis.set(xlabel='World X (m)',ylabel='World Y (m)',aspect='equal');axis.legend(ncol=4,fontsize=8,loc='lower center',bbox_to_anchor=(.5,1.05));save(fig,'trajectory_three_conditions')
    fig,axes=plt.subplots(len(gaps),1,figsize=(11,10),constrained_layout=True)
    for axis,(name,gap) in zip(np.atleast_1d(axes),gaps.items()):
        center=minimum[name].get('t_s',float(times[len(times)//2]));selected=abs(times-center)<=15;axis.plot(elapsed[selected],gap[selected],label=name);axis.axhline(0,color='red',ls='--');axis.set(xlabel='Elapsed mission time (s)',ylabel='Projected gap (m)',title=name+' closest-approach window');axis.legend()
    save(fig,'dynamic_obstacle_clearance')
    fig,axes=plt.subplots(4,1,figsize=(11,10),constrained_layout=True)
    phases=['matched_RGBD_cloud','matching_costmap_occupied','later_Nav2_plan','later_Nav2_command'];labels=['Matched RGB-D cloud','Occupied costmap','Later Nav2 plan','Later nonzero command']
    for axis,name in zip(axes,vision_evidence):
        entries=[e for e in timeline if e['object']==name];xt=[e['t_s']-start for e in entries];yt=[phases.index(e['event']) for e in entries]
        if entries:
            axis.plot(xt,yt,'o-',lw=1.2)
            for x,y,event in zip(xt,yt,entries):axis.annotate(f"sim {event['t_s']:.3f} s",(x,y),xytext=(7,-3),textcoords='offset points',fontsize=9)
            span=max(max(xt)-min(xt),.25);axis.set_xlim(min(xt)-.07*span,max(xt)+.35*span)
        else:axis.text(.5,.5,'No geometry-matched camera cloud',ha='center',transform=axis.transAxes)
        axis.set(xlabel='Elapsed mission time (s)',yticks=range(4),yticklabels=labels,ylim=(-.35,3.35),title=name)
    save(fig,'perception_navigation_timeline')
    fig,axes=plt.subplots(len(obstacles),2,figsize=(13,10),constrained_layout=True)
    for pair,name in zip(np.atleast_2d(axes),obstacles):
        entries=[entry for entry in vision_rows if name in entry.get('associations',{})];vt=np.array([entry['t_s']-start for entry in entries]);distance=[entry['associations'][name]['truth_geometry_min_distance_m'] for entry in entries];counts=[entry['associations'][name]['truth_geometry_points_within_0p12m'] for entry in entries];pair[0].scatter(vt,distance,s=9);pair[0].axhline(.12,color='red',ls='--');pair[0].set(xlabel='Elapsed mission time (s)',ylabel='Nearest point to actual collider (m)',ylim=(-.05,4),title=name+' near-object detail');pair[1].plot(vt,counts,marker='.',ms=3,lw=.8);pair[1].set(xlabel='Elapsed mission time (s)',ylabel='Camera points within 0.12 m',title=name+' geometric point support')
    save(fig,'visual_geometry_checks')
    if data['actuators']:
        a=[e for e in data['actuators'] if times[0]<=e['t']<=times[-1]];t=np.array([e['t']-start for e in a]);fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True,constrained_layout=True);axes[0].plot(t,[e['left_n'] for e in a],label='Left requested');axes[0].plot(t,[e['right_n'] for e in a],label='Right requested');axes[0].set_ylabel('Thrust before immersion (N)');axes[0].legend();axes[1].plot(t,[e['target_body_v_m_s'] for e in a],label='Target');axes[1].plot(t,[e['measured_body_v_m_s'] for e in a],label='Measured GNSS velocity');axes[1].set_ylabel('Body speed (m/s)');axes[1].legend();axes[2].plot(t,[int(e['enabled']) for e in a]);axes[2].set(xlabel='Elapsed mission time (s)',ylabel='Actuator enabled');save(fig,'thruster_feedback')
    print(json.dumps({'output':str(output),'state':summary['state'],'samples':len(times),'truth_final_goal_error_m':summary['truth_final_goal_error_m'],'minimum_gaps':minimum,'visual_match_counts':summary['visual_geometry_match_counts']},indent=2))


if __name__=='__main__':main()
