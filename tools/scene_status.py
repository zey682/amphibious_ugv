"""Inspect the generated SDF and report collision, sensor and track systems."""
import argparse,json,xml.etree.ElementTree as ET
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('world');p.add_argument('--output');a=p.parse_args();world=ET.parse(a.world).getroot().find('world');models=world.findall('model');robot=world.find("model[@name='amphibious']");sensors=robot.findall('.//sensor');names=[s.get('name') for s in sensors]
d={'world':world.get('name'),'static_models':len(models)-1,'collision_geometries':len(world.findall('.//collision')),'ordinary_rgb':len([s for s in sensors if s.get('type')=='camera']),'rgbd':len([s for s in sensors if s.get('type')=='rgbd_camera']),'gpu_lidar':len([s for s in sensors if s.get('type')=='gpu_lidar']),'lidar_vertical_samples':robot.find('.//sensor/lidar/scan/vertical/samples').text if robot.find('.//sensor/lidar/scan/vertical/samples') is not None else None,'sensors':names,'drive_plugins':[x.get('name') for x in robot.findall('plugin')],'model_names':[m.get('name') for m in models if not m.get('name').startswith(('road_','guide_line_'))]}
if a.output:Path(a.output).write_text(json.dumps(d,indent=2))
for k,v in d.items():
 if k!='model_names':print(k+':',v)
