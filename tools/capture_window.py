"""Save a real desktop window, retaining its title in a sidecar record."""
import argparse,subprocess,time,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('pattern');p.add_argument('output');a=p.parse_args();root=Path(__file__).resolve().parents[1];wrapper=str(root/'tools/in_container.sh')
ids=subprocess.check_output([wrapper,'xdotool','search','--onlyvisible','--name',a.pattern],text=True).split();wid=ids[-1]
title=subprocess.check_output([wrapper,'xdotool','getwindowname',wid],text=True).strip();subprocess.run([wrapper,'xdotool','windowactivate',wid],check=True);time.sleep(.4)
out=Path(a.output).resolve();out.parent.mkdir(parents=True,exist_ok=True);subprocess.run(['python3',str(root/'tools/xwindow_capture.py'),wid,str(out)],check=True);out.with_suffix('.json').write_text(json.dumps({'window_id':wid,'title':title,'unix_time':time.time(),'method':'X11 xwd -id (actual window pixels)'},ensure_ascii=False,indent=2))
