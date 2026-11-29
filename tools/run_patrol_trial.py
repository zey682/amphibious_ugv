"""Record a real camera-guided city lap from startup through return and stop."""
import argparse,json,os,shutil,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='自主巡线');p.add_argument('--seconds',type=float,default=900);a=p.parse_args();root=Path(__file__).resolve().parents[1];stage=root.parent/'大作业资料/实时记录/07_城区巡线返回';out=stage/'数据'/a.name;logs=stage/'日志';out.mkdir(parents=True,exist_ok=True);logs.mkdir(parents=True,exist_ok=True);wrapper=str(root/'tools/in_container.sh');dest='/evidence/07_城区巡线返回/数据/'+a.name
if (out/'telemetry.csv').exists():raise SystemExit('Choose a fresh trial name')
subprocess.run([wrapper,'python3','/work/tools/run_metadata.py',dest,'/work/generated/patrol.sdf'],check=True);shutil.copy2(root/'generated/urban_guide.json',out/'urban_guide.json')
processes={}
def start(name,args):
 print('$ tools/in_container.sh '+' '.join(args),flush=True);f=(logs/(a.name+'_'+name+'.log')).open('w');processes[name]=subprocess.Popen([wrapper]+args,stdout=f,stderr=subprocess.STDOUT);f.close()
start('录像',['python3','/work/tools/record_video.py',dest+'/视频','--seconds',str(a.seconds)])
start('录包',['ros2','bag','record','--use-sim-time','-o',dest+'/bag','/clock','/tf','/tf_static','/map','/scan','/ground_truth/odom','/odom','/gnss/fix','/cmd_vel','/control/source','/line/state','/line/error','/line/debug_image','/rgb_0/image','/trajectory'])
start('相机巡线',['ros2','launch','amphibious_navigation','urban_patrol.launch.py','output:='+dest])
began=time.monotonic()
try:
 while time.monotonic()-began<a.seconds:
  if (out/'summary.json').exists():print((out/'summary.json').read_text(),flush=True);time.sleep(3);break
  if processes['相机巡线'].poll() is not None:raise RuntimeError('Patrol launch exited')
  time.sleep(.5)
finally:
 subprocess.run(['docker','exec','amphibious-jazzy','pkill','-INT','-f','^python3 /work/tools/record_video.py '+dest],check=False)
 subprocess.run(['docker','exec','amphibious-jazzy','pkill','-INT','-f','^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record'],check=False)
 for name in ['录像','录包']:
  try:processes[name].wait(timeout=15)
  except subprocess.TimeoutExpired:print('Recorder still active:',name,flush=True)
 subprocess.run(['docker','exec','amphibious-jazzy','chown','-R',f'{os.getuid()}:{os.getgid()}',dest],check=False)
print('Patrol recording finished; live GUI remains available',flush=True)
raise SystemExit(0 if (out/'summary.json').exists() else 2)
