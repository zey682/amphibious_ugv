import argparse,subprocess,os,math
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--sensors',action='store_true');p.add_argument('--profile',default='debug');p.add_argument('--pose',nargs=6,type=float,default=[-4,-4,0.05,0,0,0]);p.add_argument('--scale',type=float,default=1);p.add_argument('--name',default='course');args=p.parse_args()
generated=root/'generated';generated.mkdir(exist_ok=True)
xacro=root/'src/amphibious_description/urdf/amphibious.urdf.xacro'
urdf=subprocess.check_output(['xacro',str(xacro),'sensors:='+str(args.sensors).lower(),'sensor_profile:='+args.profile,'scale:='+str(args.scale)],text=True)
(generated/'amphibious.urdf').write_text(urdf)
sim_urdf=urdf.replace('package://amphibious_description/',str(root/'src/amphibious_description')+'/')
(generated/'sim.urdf').write_text(sim_urdf)
r=subprocess.run(['gz','sdf','-p',str(generated/'sim.urdf')],capture_output=True,text=True,check=True)
(generated/'conversion.log').write_text(r.stderr)
model=ET.fromstring(r.stdout).find('model');model.set('name','amphibious');ET.SubElement(model,'pose').text=' '.join(map(str,args.pose))
sdf=ET.Element('sdf',version='1.9');world=ET.SubElement(sdf,'world',name=args.name)
physics=ET.SubElement(world,'physics',name='physics',type='ignored');ET.SubElement(physics,'max_step_size').text='0.002';ET.SubElement(physics,'real_time_factor').text='1.0'
for cls,filename in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Sensors','sensors'),('Imu','imu')]:
 plugin=ET.SubElement(world,'plugin',name='gz::sim::systems::'+cls,filename='gz-sim-'+filename+'-system')
 if cls=='Sensors':ET.SubElement(plugin,'render_engine').text='ogre2'
ET.SubElement(world,'gravity').text='0 0 -9.81'
scene=ET.SubElement(world,'scene');ET.SubElement(scene,'ambient').text='0.65 0.65 0.65 1';ET.SubElement(scene,'background').text='0.72 0.81 0.88 1';ET.SubElement(scene,'shadows').text='false'
light=ET.SubElement(world,'light',name='sun',type='directional');ET.SubElement(light,'pose').text='0 0 15 0 0 0';ET.SubElement(light,'diffuse').text='0.8 0.8 0.8 1';ET.SubElement(light,'direction').text='-0.5 0.2 -0.8'
def box(name,pose,size,color,collision=True):
 m=ET.SubElement(world,'model',name=name);ET.SubElement(m,'static').text='true';ET.SubElement(m,'pose').text=' '.join(map(str,pose));l=ET.SubElement(m,'link',name='link')
 for kind in ['visual']+(['collision'] if collision else []):
  item=ET.SubElement(l,kind,name=kind);g=ET.SubElement(item,'geometry');b=ET.SubElement(g,'box');ET.SubElement(b,'size').text=' '.join(map(str,size))
  if kind=='visual':
   mat=ET.SubElement(item,'material');ET.SubElement(mat,'ambient').text=color;ET.SubElement(mat,'diffuse').text=color
 return m
box('ground',[5,0,-0.1,0,0,0],[40,25,.2],'0.27 0.32 0.27 1')
# A circular closed route keeps curvature continuous at the joins.
for i in range(128):
 a=2*math.pi*i/128
 pose=[4*math.cos(a),4*math.sin(a),.001,0,0,a+math.pi/2]
 box('road_'+str(i),pose,[.215,2,.002],'0.12 0.14 0.16 1',False)
 pose[2]=.004
 box('guide_line_'+str(i),pose,[.205,.10,.003],'1 0.82 0.03 1',False)
# Four distinct collidable objects, plus boundary walls for scan matching.
for i,(x,y,l,w,h) in enumerate([(-1,0,1.2,1.2,1.2),(1,1,1.5,1,.8),(0,-1.5,.7,1,1.5),(-2,2,.9,1.2,.6)]):box('obstacle_'+str(i),[x,y,h/2,0,0,0],[l,w,h],'0.6 0.62 0.65 1')
for i,(x,y,l,w) in enumerate([(0,-6,13,.25),(0,6,13,.25),(-6,0,.25,12),(6,0,.25,12)]):box('wall_'+str(i),[x,y,.45,0,0,0],[l,w,.9],'0.55 0.42 0.30 1')
box('water_surface',[13,0,.35,0,0,0],[10,8,.015],'0.05 0.35 0.65 0.40',False)
# The shore trial is south of the pool, separate from the closed land route.
box('bank',[13,-5.6,.3,0,0,0],[3,1.2,.6],'0.50 0.44 0.32 1')
angle=math.atan2(.6,3.0)
box('water_ramp',[13,-3.5,.20,0,angle,math.pi/2],[math.hypot(3,.6),3,.20],'0.46 0.43 0.37 1')
box('approach_ramp',[13,-8.2,.20,0,-math.atan2(.6,4),math.pi/2],[math.hypot(4,.6),3,.20],'0.46 0.43 0.37 1')
# A cone positioned on the first straight; added to dedicated avoidance runs later.
# Keep the baseline path clear for line and controller calibration.
world.append(model)

ET.indent(sdf,space='  ')
(generated/(args.name+'.sdf')).write_text(ET.tostring(sdf,encoding='unicode'))
print(generated/(args.name+'.sdf'))
