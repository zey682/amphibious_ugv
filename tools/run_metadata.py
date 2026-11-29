"""Freeze a generated scene, description and working-tree hashes for one run."""
import argparse,json,hashlib,subprocess,shutil
from pathlib import Path
from datetime import datetime,timezone,timedelta
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('world');a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True);root=Path(__file__).resolve().parents[1];world=Path(a.world)
items=[world,root/'generated/amphibious.urdf',root/'generated/mission_scene_manifest.json']
for f in items:
 if f.exists():shutil.copy2(f,out/f.name)
files={str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in list((root/'src').rglob('*'))+list((root/'tools').glob('*.py')) if f.is_file() and not any(x in str(f) for x in ['__pycache__','.pyc'])}
d={'recorded_at':datetime.now(timezone(timedelta(hours=8))).isoformat(),'git_commit':subprocess.check_output(['git','-c','safe.directory='+str(root),'-C',str(root),'rev-parse','HEAD'],text=True).strip(),'git_status':subprocess.check_output(['git','-c','safe.directory='+str(root),'-C',str(root),'status','--porcelain'],text=True),'world_sha256':hashlib.sha256(world.read_bytes()).hexdigest(),'working_file_sha256':files}
(out/'run_metadata.json').write_text(json.dumps(d,ensure_ascii=False,indent=2));print('run snapshot:',out,'world SHA256:',d['world_sha256'])
