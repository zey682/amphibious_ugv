"""Capture the live Gazebo window as a command trial changes phase."""
import argparse,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--stage',required=True);p.add_argument('--name',required=True);p.add_argument('--water',action='store_true');p.add_argument('--shore',action='store_true');a=p.parse_args()
root=Path(__file__).resolve().parents[1];evidence=root.parent/'大作业资料/实施记录_履带版'/a.stage;out=evidence/'数据'/a.name;out.mkdir(parents=True,exist_ok=True)
cmd=[str(root/'tools/in_container.sh'),'python3','tools/run_motion_trial.py','--output','/evidence/'+a.stage+'/数据/'+a.name]+(['--water'] if a.water else [])+(['--shore'] if a.shore else [])
seen=set();phasefile=out/'当前阶段.txt';capture_time=[]
with (evidence/'日志'/(a.name+'.log')).open('w') as log:
 process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
 while process.poll() is None:
  if phasefile.exists():
   phase=phasefile.read_text().strip()
   if phase and phase not in seen:
    seen.add(phase);time.sleep(.8)
    dest=evidence/'截图'/(a.name+'_'+phase+'.png');subprocess.run(['gnome-screenshot','-w','-f',str(dest)],check=True)
    capture_time.append((dest.name,time.time(),phase));print(phase,flush=True)
  time.sleep(.2)
 import json
 (out/'截图时间.json').write_text(json.dumps(capture_time,indent=2))
 raise SystemExit(process.returncode)
