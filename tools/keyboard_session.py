"""Reproduce a documented teleop key sequence in a real visible terminal."""
import argparse,json,shlex,subprocess,time,os
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('output');a=p.parse_args();out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=True);root=Path(__file__).resolve().parents[1];wrapper=str(root/'tools/in_container.sh');title='键盘驾驶 teleop_twist_keyboard'
fifo=out/'keys.fifo'
if fifo.exists():fifo.unlink()
os.mkfifo(fifo)
script=out/'teleop.sh';command="docker exec -it amphibious-jazzy bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/manual -p speed:=0.25 -p turn:=0.35 -p stamped:=false'"
script.write_text('#!/usr/bin/env bash\ncd '+shlex.quote(str(root))+"\nprintf '\\033[2J\\033[H'\nprintf '%s\\n' "+shlex.quote('$ '+command)+'\n'+"script -q -c "+shlex.quote(command)+" /dev/null < "+shlex.quote(str(fifo))+"\nprintf '\\n键盘运行结束。\\n'\nread -r -p 'Enter: ' || true\n")
subprocess.run(['gnome-terminal','--title',title,'--geometry=140x37','--','bash',str(script)],check=True)
control=os.open(fifo,os.O_RDWR);time.sleep(3)
ids=subprocess.check_output([wrapper,'xdotool','search','--onlyvisible','--name',title],text=True).split();wid=ids[-1];log=[]
def snap(name):
 subprocess.run([wrapper,'xdotool','windowactivate',wid],check=True);time.sleep(.3);subprocess.run(['python3',str(root/'tools/xwindow_capture.py'),wid,str(out/(name+'.png'))],check=True)
snap('01_键盘程序启动')
for key,duration,label in [('i',4,'forward'),('k',1.5,'stop'),(',',3,'reverse'),('k',1.5,'stop2'),('j',3,'turn_left'),('k',1.5,'stop3'),('u',4,'curve_left'),('k',2,'final_stop')]:
 start=time.time();subprocess.run([wrapper,'xdotool','windowactivate',wid],check=True)
 if key=='k':os.write(control,b'k');time.sleep(duration)
 else:
  for _ in range(max(1,int(duration*10))):os.write(control,key.encode());time.sleep(.1)
 log.append({'key':key,'phase':label,'requested_wall_seconds':duration,'start_unix':start,'end_unix':time.time(),'input':'documented keyboard byte replay into actual teleop program via script PTY'})
 if label=='turn_left':snap('02_键盘转向过程')
snap('03_键盘运行完成');os.write(control,b'\x03');os.close(control);(out/'key_sequence.json').write_text(json.dumps(log,ensure_ascii=False,indent=2));print('key sequence completed')
