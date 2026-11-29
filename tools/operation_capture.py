"""Execute commands in a visible terminal and capture that terminal after completion."""
import argparse,json,os,shlex,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('name');p.add_argument('stage');p.add_argument('--commands',required=True);p.add_argument('--wait',type=float,default=180);a=p.parse_args()
root=Path(__file__).resolve().parents[1];ev=root.parent/'大作业资料/实时记录'/a.stage
for part in ['截图','日志','脚本']: (ev/part).mkdir(parents=True,exist_ok=True)
commands=json.loads(a.commands);title='实验操作 '+a.name;script=ev/'脚本'/(a.name+'.sh');done=ev/'日志'/(a.name+'.done');log=ev/'日志'/(a.name+'.txt')
lines=['#!/usr/bin/env bash','set -uo pipefail',f'cd {shlex.quote(str(root))}',"printf '\\033[2J\\033[H'",f'printf "%s\\n\\n" {shlex.quote(title)}',f'exec > >(tee {shlex.quote(str(log))}) 2>&1']
for cmd in commands:
 lines += [f'printf "\\n$ %s\\n" {shlex.quote(cmd)}',cmd,'operation_status=$?', 'printf "[exit=%s]\\n" "$operation_status"','if [ "$operation_status" -ne 0 ]; then break_marker=failed; fi']
lines += [f'touch {shlex.quote(str(done))}',"printf '\\n操作输出已保存，截图后可关闭此终端。\\n'","read -r -p 'Enter: ' || true"]
script.write_text('\n'.join(lines)+'\n');done.unlink(missing_ok=True)
subprocess.run(['gnome-terminal','--title',title,'--geometry=145x38','--','bash',str(script)],check=True)
start=time.monotonic()
while not done.exists() and time.monotonic()-start<a.wait:time.sleep(.25)
wrapper=str(root/'tools/in_container.sh');ids=subprocess.check_output([wrapper,'xdotool','search','--onlyvisible','--name',title],text=True).split();wid=ids[-1]
subprocess.run([wrapper,'xdotool','windowactivate',wid],check=True);time.sleep(.5)
image=ev/'截图'/(a.name+'.png');subprocess.run(['python3',str(root/'tools/xwindow_capture.py'),wid,str(image)],check=True)
image.with_suffix('.json').write_text(json.dumps({'title':title,'commands':commands,'wall_unix_time':time.time(),'complete':done.exists(),'screenshot_method':'X11 xwd -id (actual window pixels)','raw_log':str(log.relative_to(ev))},ensure_ascii=False,indent=2));print(image)
