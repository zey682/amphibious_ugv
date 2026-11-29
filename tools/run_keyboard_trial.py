"""Start measurement before replaying keys into the actual teleop terminal."""
import subprocess,time,signal
from pathlib import Path
root=Path(__file__).resolve().parents[1];evidence=root.parent/'大作业资料/实时记录';stage=evidence/'05_键盘与动力响应';wrapper=str(root/'tools/in_container.sh');processes=[]
for folder in [stage/'数据/键盘驾驶',stage/'数据/正式键盘操作',evidence/'03_车辆建模与履带/数据/整车驾驶录像']:folder.mkdir(parents=True,exist_ok=True)
for name,cmd in [('键盘测量',[wrapper,'python3','/work/tools/telemetry_recorder.py','/evidence/05_键盘与动力响应/数据/键盘驾驶','--seconds','75']),('整车录像',[wrapper,'python3','/work/tools/record_video.py','/evidence/03_车辆建模与履带/数据/整车驾驶录像','--seconds','75'])]:
 f=(stage/'日志'/(name+'.log')).open('w');processes.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT));f.close()
time.sleep(3)
subprocess.run(['python3',str(root/'tools/keyboard_session.py'),str(stage/'数据/正式键盘操作')],check=True)
for process in processes:process.wait()
print('Keyboard trial recordings completed')
