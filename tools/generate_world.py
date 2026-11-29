import argparse,subprocess,os,math
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--sensors',action='store_true');p.add_argument('--patrol-line',action='store_true');p.add_argument('--environment',choices=['mission','inspection'],default='mission');p.add_argument('--profile',default='formal');p.add_argument('--pose',nargs=6,type=float);p.add_argument('--scale',type=float,default=1);p.add_argument('--name',default='mission');args=p.parse_args()
generated=root/'generated';generated.mkdir(exist_ok=True)
xacro=root/'src/amphibious_description/urdf/amphibious.urdf.xacro'
urdf=subprocess.check_output(['xacro',str(xacro),'sensors:='+str(args.sensors).lower(),'sensor_profile:='+args.profile,'scale:='+str(args.scale)],text=True)
(generated/'amphibious.urdf').write_text(urdf)
sim_urdf=urdf.replace('package://amphibious_description/',str(root/'src/amphibious_description')+'/')
(generated/'sim.urdf').write_text(sim_urdf)
r=subprocess.run(['gz','sdf','-p',str(generated/'sim.urdf')],capture_output=True,text=True,check=True)
(generated/'conversion.log').write_text(r.stderr)
model=ET.fromstring(r.stdout).find('model');model.set('name','amphibious')
sdf=ET.Element('sdf',version='1.9');world=ET.SubElement(sdf,'world',name=args.name)
physics=ET.SubElement(world,'physics',name='physics',type='ignored');ET.SubElement(physics,'max_step_size').text='0.002';ET.SubElement(physics,'real_time_factor').text='1.0'
for cls,filename in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Sensors','sensors'),('Imu','imu'),('NavSat','navsat')]:
 plugin=ET.SubElement(world,'plugin',name='gz::sim::systems::'+cls,filename='gz-sim-'+filename+'-system')
 if cls=='Sensors':ET.SubElement(plugin,'render_engine').text='ogre2'
ET.SubElement(world,'gravity').text='0 0 -9.81'
spherical=ET.SubElement(world,'spherical_coordinates')
for tag,value in [('surface_model','EARTH_WGS84'),('latitude_deg','39.9'),('longitude_deg','116.4'),('elevation','0'),('heading_deg','0')]:ET.SubElement(spherical,tag).text=value
scene=ET.SubElement(world,'scene');ET.SubElement(scene,'ambient').text='0.65 0.65 0.65 1';ET.SubElement(scene,'background').text='0.72 0.81 0.88 1';ET.SubElement(scene,'shadows').text='false';ET.SubElement(scene,'grid').text='false'
light=ET.SubElement(world,'light',name='sun',type='directional');ET.SubElement(light,'pose').text='0 0 15 0 0 0';ET.SubElement(light,'diffuse').text='0.8 0.8 0.8 1';ET.SubElement(light,'direction').text='-0.5 0.2 -0.8'
def box(name,pose,size,color,collision=True):
 m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=' '.join(map(str,pose));l=ET.SubElement(m,'link',name='link')
 for kind in ['visual']+(['collision'] if collision else []):
  item=ET.SubElement(l,kind,name=kind);g=ET.SubElement(item,'geometry');b=ET.SubElement(g,'box');ET.SubElement(b,'size').text=' '.join(map(str,size))
  if kind=='visual':
   mat=ET.SubElement(item,'material');ET.SubElement(mat,'ambient').text=color;ET.SubElement(mat,'diffuse').text=color
 return m
if args.environment=='mission':
 from mission_scene import populate_mission_scene
 manifest=populate_mission_scene(world,box)
 ET.SubElement(world,'plugin',name='gz::sim::systems::Contact',filename='gz-sim-contact-system')
 for obstacle_name in ['floating_log_0','floating_log_1','floating_log_2','urban_cone']:
  body=world.find("model[@name='"+obstacle_name+"']/link")
  sensor=ET.SubElement(body,'sensor',name='obstacle_contact',type='contact')
  ET.SubElement(sensor,'always_on').text='true';ET.SubElement(sensor,'update_rate').text='30'
  contact=ET.SubElement(sensor,'contact')
  ET.SubElement(contact,'collision').text=body.find('collision').get('name')
  ET.SubElement(contact,'topic').text='/mission/obstacles/'+obstacle_name+'/contacts'
 if args.patrol_line:
  from urban_guide import add_urban_guide
  patrol=add_urban_guide(world)
  spawn=args.pose or patrol['start_pose_world']
 else:spawn=args.pose or manifest['start_pose']
else:
 for previous in list(world.findall('model')):world.remove(previous)
 box('inspection_floor',[0,0,-.05,0,0,0],[20,20,.1],'0.32 0.35 0.33 1')
 spawn=args.pose or [0,0,.12,0,0,0]
 model.find("plugin[@name='amphibious::WaterSystem']/water_bounds").text='1000 1001 1000 1001'
ET.SubElement(model,'pose').text=' '.join(map(str,spawn))
if args.sensors:
 # An external view is rendered by Gazebo for the continuous mission recording.
 # It is a passive camera on the moving base, separate from the perception rig.
 link=model.find("link[@name='base_link']")
 sensor=ET.SubElement(link,'sensor',name='mission_video',type='camera')
 ET.SubElement(sensor,'pose').text='-2.7 -3.0 2.1 0 0.40 0.838'
 ET.SubElement(sensor,'always_on').text='true';ET.SubElement(sensor,'update_rate').text='12'
 ET.SubElement(sensor,'topic').text='/video/third_person'
 camera=ET.SubElement(sensor,'camera');ET.SubElement(camera,'horizontal_fov').text='1.2'
 im=ET.SubElement(camera,'image');ET.SubElement(im,'width').text='960';ET.SubElement(im,'height').text='600';ET.SubElement(im,'format').text='R8G8B8'
 clip=ET.SubElement(camera,'clip');ET.SubElement(clip,'near').text='.05';ET.SubElement(clip,'far').text='180'
# Explicit SDF materials remain visible after fixed-link reduction and retain the
# public chassis geometry while distinguishing the course flotation hardware.
for visual in model.findall('.//visual'):
 name=visual.get('name','')
 color=None
 if 'chassis' in name:color='.83 .38 .055 1'
 elif 'sealed_hull' in name or 'sensor_deck' in name:color='.16 .22 .18 1'
 elif 'post' in name or 'plate' in name or 'bracket' in name or 'mast' in name or 'foot' in name:color='.36 .40 .40 1'
 elif 'housing' in name:color='.035 .045 .05 1'
 elif 'lens' in name:color='.03 .18 .26 1'
 if color:
  material=visual.find('material')
  if material is None:material=ET.SubElement(visual,'material')
  for tag in ['ambient','diffuse']:
   element=material.find(tag)
   if element is None:element=ET.SubElement(material,tag)
   element.text=color
world.append(model)

ET.indent(sdf,space='  ')
(generated/(args.name+'.sdf')).write_text(ET.tostring(sdf,encoding='unicode'))
print(generated/(args.name+'.sdf'))
