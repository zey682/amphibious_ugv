"""Run one real mission with recorders started before the start service call."""
import argparse,json,re,subprocess,time,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('name');p.add_argument('--seconds',type=float,default=700);a=p.parse_args()
if not re.fullmatch(r'[\w\u4e00-\u9fff-]+',a.name):raise SystemExit('Use a simple trial name')
root=Path(__file__).resolve().parents[1];stage=root.parent/'大作业资料/实时记录/06_连续任务';out=stage/'数据'/a.name;out.mkdir(parents=True,exist_ok=True);logs=stage/'日志';logs.mkdir(parents=True,exist_ok=True);wrapper=str(root/'tools/in_container.sh');container='/evidence/06_连续任务/数据/'+a.name
if (out/'mission_events.jsonl').exists():raise SystemExit('Choose a fresh trial name')
processes={}
def run(name,arguments):
 print('$ tools/in_container.sh '+' '.join(arguments),flush=True)
 f=(logs/(a.name+'_'+name+'.log')).open('w');processes[name]=subprocess.Popen([wrapper]+arguments,stdout=f,stderr=subprocess.STDOUT);f.close()
subprocess.run([wrapper,'python3','/work/tools/run_metadata.py',container,'/work/generated/mission.sdf'],check=True)
run('仿真导航',['ros2','launch','amphibious_navigation','mission_navigation.launch.py','world:=/work/generated/mission.sdf','autostart:=false','output:='+container])
run('测量',['python3','/work/tools/telemetry_recorder.py',container,'--seconds',str(a.seconds)])
run('录像',['python3','/work/tools/record_video.py',container+'/视频','--seconds',str(a.seconds)])
run('录包',['ros2','bag','record','--use-sim-time','-o',container+'/bag','/clock','/tf','/tf_static','/ground_truth/odom','/odom','/track/odom_raw','/imu/data','/gnss/fix','/perception/terrain_obstacles','/perception/terrain_scan_status','/scan','/map','/cmd_vel','/cmd_vel/navigation','/actuators/thruster_forces','/actuators/status','/control/source','/mission/state','/mission/path','/mission/visited_path','/vision/obstacle_points','/vision/obstacle_status','/depth_front/image','/depth_front/depth','/depth_front/camera_info','/vision/debug_image','/vision/detection_status','/vision/cone_points','/vision/cone_center','/global_costmap/costmap','/plan','/water/submerged_fraction','/water/buoyancy_n']+[f'/obstacles/{name}/state' for name in ['floating_log_0','floating_log_1','floating_log_2']]+[f'/obstacles/{name}/contacts' for name in ['floating_log_0','floating_log_1','floating_log_2','urban_cone']])
started=time.monotonic();armed=False
try:
 while time.monotonic()-started<a.seconds:
  if not armed and (out/'视频/首帧.png').exists() and (out/'mission_events.jsonl').exists():
   time.sleep(2)
   print('$ tools/in_container.sh ros2 service call /mission/start std_srvs/srv/Trigger {}',flush=True)
   response=subprocess.run([wrapper,'ros2','service','call','/mission/start','std_srvs/srv/Trigger','{}'],capture_output=True,text=True,timeout=20);print(response.stdout,flush=True);(out/'start_service.txt').write_text(response.stdout+response.stderr);armed=response.returncode==0
  if (out/'mission_summary.json').exists():print((out/'mission_summary.json').read_text(),flush=True);time.sleep(3);break
  if processes['仿真导航'].poll() is not None:raise RuntimeError('Simulation/navigation launch exited; see raw log')
  time.sleep(.5)
finally:
 for tool in ['record_video','telemetry_recorder']:
  pattern='^python3 /work/tools/'+tool+r'\.py '+re.escape(container)
  subprocess.run(['docker','exec','amphibious-jazzy','pkill','-INT','-f',pattern],check=False)
 subprocess.run(['docker','exec','amphibious-jazzy','pkill','-INT','-f','^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record'],check=False)
 for name in ['测量','录像','录包']:
  try:processes[name].wait(timeout=15)
  except subprocess.TimeoutExpired:print('Recorder remains active:',name,flush=True)
 subprocess.run(['docker','exec','amphibious-jazzy','chown','-R',f'{os.getuid()}:{os.getgid()}',container],check=False)
print('Recorders closed; simulator remains available for GUI inspection',flush=True)
if not (out/'mission_summary.json').exists():raise SystemExit(2)
raise SystemExit(0 if json.loads((out/'mission_summary.json').read_text())['state']=='complete' else 1)
