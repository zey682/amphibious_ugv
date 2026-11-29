"""Project actual scene collision geometry and sweep the vehicle footprint."""
import functools
if not hasattr(functools,'cache'):functools.cache=functools.lru_cache(maxsize=None)
from pathlib import Path
import math,json,xml.etree.ElementTree as E,hashlib,csv,shutil
import numpy as np
import trimesh,logging
logging.getLogger("trimesh").setLevel(logging.CRITICAL)
import argparse
ROOT=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser();parser.add_argument('--world',default=str(ROOT/'generated/mission.sdf'));parser.add_argument('--output',default=str(ROOT.parent/'大作业资料/实时记录/02_场景搜集/数据'));args=parser.parse_args();WORLD=Path(args.world);OUT=Path(args.output);OUT.mkdir(exist_ok=True,parents=True)
def transform(pose):
 v=list(map(float,pose.split())) if pose else [0]*6;x,y,z,roll,pitch,yaw=v
 c,s=math.cos,math.sin
 rx=np.array([[1,0,0],[0,c(roll),-s(roll)],[0,s(roll),c(roll)]]);ry=np.array([[c(pitch),0,s(pitch)],[0,1,0],[-s(pitch),0,c(pitch)]]);rz=np.array([[c(yaw),-s(yaw),0],[s(yaw),c(yaw),0],[0,0,1]])
 m=np.eye(4);m[:3,:3]=rz@ry@rx;m[:3,3]=[x,y,z];return m
def hull(points):
 p=sorted(set(tuple(v) for v in points))
 if len(p)<3:return p
 def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
 lo=[]
 for v in p:
  while len(lo)>1 and cross(lo[-2],lo[-1],v)<=0:lo.pop()
  lo.append(v)
 hi=[]
 for v in reversed(p):
  while len(hi)>1 and cross(hi[-2],hi[-1],v)<=0:hi.pop()
  hi.append(v)
 return lo[:-1]+hi[:-1]
def vertices(g):
 if g.find('box') is not None:
  d=list(map(float,g.findtext('box/size').split()));v=np.array([[a*d[0]/2,b*d[1]/2,c*d[2]/2] for a in [-1,1] for b in [-1,1] for c in [-1,1]]);faces=np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]]);return v,faces
 if g.find('cylinder') is not None:
  r=float(g.findtext('cylinder/radius'));l=float(g.findtext('cylinder/length'));v=np.array([[r*math.cos(a),r*math.sin(a),z] for a in np.linspace(0,2*math.pi,96,endpoint=False) for z in [-l/2,l/2]]);faces=[]
  for i in range(96):
   a=2*i;b=2*((i+1)%96);faces.extend([(a,b,a+1),(b,b+1,a+1)])
  return v,np.array(faces)
 if g.find('mesh') is not None:
  uri=g.findtext('mesh/uri');p=Path(uri.replace('/work/',str(ROOT)+'/'));scale=np.array(list(map(float,g.findtext('mesh/scale','1 1 1').split())))
  m=trimesh.load(p,force='mesh',process=False);v=np.asarray(m.vertices)
  # COLLADA length units are explicitly converted by Gazebo's mesh loader.
  unit=1.
  if p.suffix.lower()=='.dae':
   u=E.parse(p).getroot().find('{*}asset/{*}unit');unit=float(u.get('meter','1')) if u is not None else 1.
  # Trimesh's COLLADA loader keeps the source coordinate units.
  return v*scale*unit,np.array(m.faces)
 raise ValueError(E.tostring(g,encoding='unicode')[:100])
def point_segment(p,a,b):
 p,a,b=np.array(p),np.array(a),np.array(b);d=b-a;t=np.clip(np.dot(p-a,d)/(np.dot(d,d) or 1),0,1);return float(np.linalg.norm(p-(a+t*d)))
def distance(a,b,limit):
 aa=np.array(a);bb=np.array(b)
 dx=max(0.,float(aa[:,0].min()-bb[:,0].max()),float(bb[:,0].min()-aa[:,0].max()));dy=max(0.,float(aa[:,1].min()-bb[:,1].max()),float(bb[:,1].min()-aa[:,1].max()))
 lower=math.hypot(dx,dy)
 if lower>=limit and lower>0:return lower
 intersect=True
 for poly in [a,b]:
  for p,q in zip(poly,poly[1:]+poly[:1]):
   edge=np.array(q)-p;axis=np.array([-edge[1],edge[0]]);pa=np.array(a)@axis;pb=np.array(b)@axis
   if max(pa)<min(pb) or max(pb)<min(pa):intersect=False;break
  if not intersect:break
 if intersect:return 0.
 return min([point_segment(p,x,y) for p in a for x,y in zip(b,b[1:]+b[:1])]+[point_segment(p,x,y) for p in b for x,y in zip(a,a[1:]+a[:1])])
snapshot=OUT/'路线净空场景快照.sdf'
if WORLD.resolve()!=snapshot.resolve():shutil.copyfile(WORLD,snapshot)
WORLD=snapshot
world=E.parse(WORLD).getroot().find('world');obstacles=[];failures=[]
for model in world.findall('model'):
 name=model.get('name')
 if name=='rolling_muddy_banks' or name.startswith('scene_camera'):continue
 mt=transform(model.findtext('pose'))
 for link in model.findall('link'):
  lt=mt@transform(link.findtext('pose'))
  for collision in link.findall('collision'):
   try:
    v,faces=vertices(collision.find('geometry'));m=lt@transform(collision.findtext('pose'));v=v@m[:3,:3].T+m[:3,3]
    clipped=[]
    for face in faces:
     poly3=[a for a in v[face]]
     for bound,sign in [(.43,1),(1.8,-1)]:
      new=[]
      for a,b in zip(poly3,poly3[1:]+poly3[:1]):
       inside_a=(a[2]-bound)*sign>=0;inside_b=(b[2]-bound)*sign>=0
       if inside_a:new.append(a)
       if inside_a!=inside_b:new.append(a+(b-a)*((bound-a[2])/(b[2]-a[2])))
      poly3=new
      if not poly3:break
     clipped.extend(poly3)
    if not clipped:continue
    poly=hull(np.array(clipped)[:,:2]);obstacles.append({'name':name+'/'+collision.get('name','collision'),'model':name,'polygon':poly,'z_range':[float(v[:,2].min()),float(v[:,2].max())],'intentional':name=='urban_cone' or name.startswith('floating_log')})
   except Exception as e:failures.append({'model':name,'error':str(e)})
print('projected obstacles',len(obstacles),'failures',failures,flush=True)
results={};records=[]
for label,xs in [('city_straight_without_task_obstacle',np.arange(32,68.001,.1)),('banks_without_floating_task_obstacles',np.arange(-18,32.001,.1))]:
 minimum=1e9;closest=None;hits=[]
 for x in xs:
  rect=[(x-.8,-.59),(x+.8,-.59),(x+.8,.59),(x-.8,.59)]
  for ob in obstacles:
   if ob['intentional'] or ob['z_range'][1]<.45 or ob['z_range'][0]>1.8:continue
   d=distance(rect,ob['polygon'],minimum)
   if d<minimum:minimum=d;closest={'x':float(x),'obstacle':ob['name']}
   if d==0:hits.append({'x':float(x),'obstacle':ob['name']})
 results[label]={'minimum_projected_clearance_m':minimum,'closest':closest,'overlap_count':len(hits),'overlap_samples':hits[:25]}
# Pass below the expected urban cone; this is a geometric corridor example,
# not a claim that a controller followed this trajectory.
minimum=1e9;closest=None;hits=[]
for x in np.arange(46,62.001,.1):
 if x<48:y=0.;dy=0.
 elif x<52:t=(x-48)/4;y=-.75*(3*t*t-2*t*t*t);dy=-.75*(6*t-6*t*t)/4
 elif x<56:y=-.75;dy=0.
 elif x<60:t=(x-56)/4;y=-.75+.75*(3*t*t-2*t*t*t);dy=.75*(6*t-6*t*t)/4
 else:y=0.;dy=0.
 yaw=math.atan(dy);c,s=math.cos(yaw),math.sin(yaw);rect=[(x+a*c-b*s,y+a*s+b*c) for a,b in [(-.8,-.59),(.8,-.59),(.8,.59),(-.8,.59)]]
 for ob in obstacles:
  if ob['model'].startswith('floating_log') or ob['z_range'][1]<.45 or ob['z_range'][0]>1.8:continue
  d=distance(rect,ob['polygon'],minimum)
  if d<minimum:minimum=d;closest={'x':float(x),'y':float(y),'yaw':yaw,'obstacle':ob['name']}
  if d==0:hits.append({'x':float(x),'obstacle':ob['name']})
results['urban_cone_bypass_geometry_example']={'minimum_projected_clearance_m':minimum,'closest':closest,'overlap_count':len(hits),'overlap_samples':hits[:25]}
report={'world':str(WORLD),'world_sha256':hashlib.sha256(WORLD.read_bytes()).hexdigest(),'vehicle_swept_rectangle_m':[1.6,1.18],'method':'Convex projections of actual SDF collision triangles clipped to world z=.43..1.80m vehicle-height band after poses and mesh scales, 0.10m sweep spacing. Overhead lamp arms are excluded only by their actual height. Conservative horizontal envelope; ground support mesh excluded. Cylinder circles sampled at96 angles. Not a dynamics or navigation success claim.','excluded_expected_task_obstacles':['urban_cone','floating_log_0','floating_log_1','floating_log_2'],'projection_failures':failures,'obstacles':obstacles,'results':results}
(OUT/'路线碰撞净空核验.json').write_text(json.dumps(report,indent=2));print(json.dumps(results,indent=2),flush=True)
