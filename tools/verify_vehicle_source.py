"""Recheck retained public files against the workspace's vehicle mesh originals."""
from pathlib import Path
import hashlib,json
from xml.etree import ElementTree as ET
root=Path(__file__).resolve().parents[1]
ev=root.parent/'大作业资料/实时记录/01_公开模型与装配'
source=root/'third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1'
public=ev/'来源/公开原始模型'
metadata=json.loads((ev/'来源/Fuel实时元数据.json').read_text())
print('Fuel public vehicle:',metadata['name'])
print('Owner:',metadata['owner'],' Version:',metadata['version'],' Private:',metadata['private'])
print('License:',metadata['license_name'])
print('Source: https://app.gazebosim.org/OpenRobotics/fuel/models/'+metadata['name'])
checks=[]
for file in sorted(public.rglob('*')):
 if not file.is_file():continue
 relative=file.relative_to(public);local=source/relative
 checks.append({'file':relative.as_posix(),'byte_identical':local.exists() and file.read_bytes()==local.read_bytes(),'public_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'local_sha256':hashlib.sha256(local.read_bytes()).hexdigest() if local.exists() else None})
semantic=ET.canonicalize((public/'model.sdf').read_text(),strip_text=True)==ET.canonicalize((source/'model.sdf').read_text(),strip_text=True)
print('Retained public files:',len(checks),' Byte-identical:',sum(c['byte_identical'] for c in checks))
print('model.sdf canonical XML identical:',semantic)
for name in ['meshes/Titan_Visual.dae','meshes/Track_Assembly.STL']:
 c=next(c for c in checks if c['file']==name)
 print(name,' byte identical:',c['byte_identical']);print('  SHA256:',c['public_sha256'])
result={'model':metadata['name'],'files':checks,'sdf_canonical_identical':semantic,'all_mesh_bytes_identical':all(c['byte_identical'] for c in checks if c['file'].startswith('meshes/')),'comparison_scope':'Retained fresh Fuel v10 HTTP files versus workspace originals, not derived meshes or the final assembly.'}
(ev/'来源/当前原件核验结果.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
raise SystemExit(0 if result['all_mesh_bytes_identical'] and semantic else 1)
