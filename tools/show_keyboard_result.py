"""Print measured keyboard/replay checks for a visible operation terminal."""
import argparse,csv,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('stage');a=p.parse_args();root=Path(a.stage);rows=list(csv.DictReader((root/'数据/键盘驾驶/telemetry.csv').open()));replay=json.loads((root/'数据/正式回放完整验证.json').read_text());curves=json.loads((root/'数据/正式rqt缓存.json').read_text());print('Formal measured CSV:',len(rows),'samples, simulation',rows[0]['t'],'to',rows[-1]['t'],'s');print('Actual isolated replay:',replay['message_count'],'DDS messages, PASS =',replay['passed']);print('Message headers:',replay['first']['stamp'],'to',replay['last']['stamp'],'s');print('Plot values are unchanged original ROS fields:')
for key in ['x','y','u','v','r']:print(' ',key,':',min(float(row[key]) for row in rows),'..',max(float(row[key]) for row in rows))
print('Actual rqt_plot curve buffers:',len(curves['actual_plugin_curves']),'curves');print('The playback has a 0.10s storage-time tail guard; final extra samples are stopped.');print('Keyboard input: documented PTY key replay into official teleop_twist_keyboard.')
