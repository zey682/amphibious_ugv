"""Print compact measurements from preserved JSON, suitable for a terminal screenshot."""
import argparse,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('file');a=p.parse_args();d=json.loads(Path(a.file).read_text())
if 'topics' in d:
 print('ROS sensor receive validation (measured messages, not configured topic names)')
 print('topic                           count   size / frame                     sim_Hz   TF')
 for name,r in sorted(d['topics'].items()):
  size=f"{r.get('width','')}x{r.get('height','')}" if 'width' in r else r['frame']
  print(f"{name:31} {r['count']:5}   {size:31} {r['sim_hz']:6.2f}   {bool(r['tf_to_base'])}")
 print('MISSING:',d['missing'],'PASSED:',d['passed'])
elif 'cases' in d:
 print('scale  mass(kg)  hull_dimensions(m)   positive_inertia')
 for r in d['cases']:print(r['scale'],r['mass_kg'],r['hull_size_m'],all(min(x['principal_kg_m2'])>0 for x in r['inertias']))
 print('PASSED:',d['passed'])
elif 'tests' in d:
 for r in d['tests']:print(r['test'], 'PASS' if r['passed'] else 'FAIL',r['actual'])
 print('ALL PASSED:',d['passed'])
else:print(json.dumps(d,ensure_ascii=False,indent=2))
