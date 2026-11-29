"""Validate independent scale cases from the expanded description."""
import subprocess,xml.etree.ElementTree as ET,json,argparse
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--output',default='/evidence/02_Xacro建模/数据');args=p.parse_args()
out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
cases=[]
for scale in [.75,1,1.25]:
 text=subprocess.check_output(['xacro','/work/src/amphibious_description/urdf/amphibious.urdf.xacro',f'scale:={scale}','sensors:=true','sensor_profile:=formal'],text=True)
 (out/f'scale_{scale}.urdf').write_text(text);root=ET.fromstring(text);mass=0;inertias=[]
 for link in root.findall('link'):
  inertial=link.find('inertial')
  if inertial is None:continue
  mass+=float(inertial.find('mass').get('value'));i=inertial.find('inertia').attrib
  mat=np.array([[float(i['ixx']),float(i['ixy']),float(i['ixz'])],[float(i['ixy']),float(i['iyy']),float(i['iyz'])],[float(i['ixz']),float(i['iyz']),float(i['izz'])]])
  assert np.linalg.eigvalsh(mat).min()>0
  inertias.append({'link':link.get('name'),'principal_kg_m2':list(np.linalg.eigvalsh(mat))})
 hull=root.find("link[@name='base_link']/collision/geometry/box").get('size')
 assert len(root.findall('gazebo/sensor'))==13
 assert abs(mass-110*scale**3)<1e-8
 cases.append({'scale':scale,'mass_kg':mass,'hull_size_m':hull,'inertias':inertias,'sensors':13})
(out/'scale_validation.json').write_text(json.dumps({'passed':True,'cases':cases},indent=2));print(json.dumps(cases,indent=2))
