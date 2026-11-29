"""A continuous inspection marking follows one real city block's streets."""
import json,math,xml.etree.ElementTree as ET
from pathlib import Path

def add_urban_guide(world):
 from mission_scene import _mesh_files,GROUND_Z
 points=[]
 def straight(a,b):
  n=max(1,math.ceil(math.dist(a,b)/.07))
  points.extend([(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n)])
 def arc(center,start):
  radius=.9;n=24
  points.extend([(center[0]+radius*math.cos(start+i*math.pi/2/n),center[1]+radius*math.sin(start+i*math.pi/2/n)) for i in range(n)])
 straight((35.65,0),(47.35,0));arc((47.35,.9),-math.pi/2)
 straight((48.25,.9),(48.25,19.35));arc((47.35,19.35),0)
 straight((47.35,20.25),(35.65,20.25));arc((35.65,19.35),math.pi/2)
 straight((34.75,19.35),(34.75,.9));arc((35.65,.9),math.pi)
 vertices=[];faces=[];uv=[]
 for a,b in zip(points,points[1:]+points[:1]):
  dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);nx,ny=-dy/length*.04,dx/length*.04;i=len(vertices)
  vertices.extend([(a[0]+nx,a[1]+ny,GROUND_Z+.023),(a[0]-nx,a[1]-ny,GROUND_Z+.023),(b[0]-nx,b[1]-ny,GROUND_Z+.023),(b[0]+nx,b[1]+ny,GROUND_Z+.023)])
  faces.extend([(i,i+1,i+2),(i,i+2,i+3)]);uv.extend([(0,0),(0,1),(1,1),(1,0)])
 mesh,_=_mesh_files('urban_inspection_marking',vertices,faces,uv)
 model=ET.SubElement(world,'model',name='urban_inspection_marking');ET.SubElement(model,'static').text='true';link=ET.SubElement(model,'link',name='marking');visual=ET.SubElement(link,'visual',name='yellow_marking');geometry=ET.SubElement(visual,'geometry');ET.SubElement(ET.SubElement(geometry,'mesh'),'uri').text=str(mesh)
 material=ET.SubElement(visual,'material')
 for key in ['ambient','diffuse','emissive']:ET.SubElement(material,key).text='1 .82 .02 1' if key!='emissive' else '.15 .10 0 1'
 data={'points_world':points,'closed':True,'line_width_m':.08,'corner_radius_m':.9,'start_pose_world':[38,0,.57,0,0,0],'source':'Inspection marking along the existing citysim-derived street grid; visual only, no collision'}
 target=Path(__file__).resolve().parents[1]/'generated/urban_guide.json';target.write_text(json.dumps(data,indent=2));return data
