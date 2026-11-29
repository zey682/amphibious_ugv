"""Run and capture a bounded motion experiment in a live Gazebo window."""
import argparse,subprocess,time,json,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('stage');p.add_argument('name');p.add_argument('--water',action='store_true');p.add_argument('--shore',action='store_true');a=p.parse_args();root=Path(__file__).resolve().parents[1];evidence=root.parent/'大作业资料/实时记录'/a.stage;out=evidence/'数据'/a.name;out.mkdir(parents=True,exist_ok=True);wrapper=str(root/'tools/in_container.sh')
cmd=[wrapper,'python3','/work/tools/run_motion_trial.py','--output','/evidence/'+a.stage+'/数据/'+a.name]+(['--water'] if a.water else [])+(['--shore'] if a.shore else []);seen=set();records=[]
subprocess.run(['docker','exec','amphibious-jazzy','chown',f'{os.getuid()}:{os.getgid()}','/evidence/'+a.stage+'/数据/'+a.name],check=True)
with (evidence/'日志'/(a.name+'.log')).open('w') as f:
 process=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT)
 while process.poll() is None:
  phasefile=out/'当前阶段.txt'
  if phasefile.exists():
   phase=phasefile.read_text().strip()
   if phase and phase not in seen:
    seen.add(phase);time.sleep(.8);dest=evidence/'截图'/(a.name+'_'+phase+'.png')
    subprocess.run(['python3',str(root/'tools/capture_window.py'),'Gazebo Sim',str(dest)],check=True)
    records.append({'file':dest.name,'phase':phase,'unix_time':time.time()})
  time.sleep(.2)
(out/'screenshots.json').write_text(json.dumps(records,indent=2));raise SystemExit(process.returncode)
