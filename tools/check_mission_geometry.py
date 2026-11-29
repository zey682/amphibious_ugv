"""Independent analytic checks for continuous projected collision primitives."""
import argparse,json,math
from pathlib import Path
import numpy as np
from mission_geometry import Primitive,pose_matrix,projection_distance,union_gap,urdf_primitives
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--urdf');a=p.parse_args();checks={}
def shape(kind,dims,pose):return Primitive('test',kind,dims,np.eye(4)).world(pose_matrix(pose))
def retain(name,actual,expected):checks[name]={'observed_m':actual,'analytic_m':expected,'passed':abs(actual-expected)<1e-7}
box=shape('box',[2,2,2],[0]*6);retain('separated_boxes',projection_distance(box,shape('box',[2,2,2],[5,0,0,0,0,0]))[0],3)
retain('vertical_cylinders',projection_distance(shape('cylinder',[1,1],[0]*6),shape('cylinder',[1,1],[4,0,0,0,0,0]))[0],2)
retain('rotated_square_and_point',projection_distance(shape('box',[2,2,1],[0,0,0,0,0,math.pi/4]),shape('box',[0,0,0],[3,0,0,0,0,0]))[0],3-math.sqrt(2))
retain('horizontal_cylinder_and_cone_collider',projection_distance(shape('cylinder',[.2,2],[0,0,0,0,math.pi/2,0]),shape('cylinder',[.1,.6],[2,0,0,0,0,0]))[0],.9)
retain('overlapping_boxes',projection_distance(box,shape('box',[2,2,2],[.5,.5,0,0,0,.2]))[0],0)
vehicle=[shape('box',[1.45,.8,.4],[0,0,.2,0,0,0])]
for side in [-1,1]:
 vehicle.append(shape('box',[1.2,.18,.4],[0,side*.5,.2,0,0,0]))
 for end in [-1,1]:vehicle.append(shape('cylinder',[.2,.18],[end*.6,side*.5,.2,math.pi/2,0,0]))
retain('seven_collision_union_front_cutout',union_gap(vehicle,[shape('box',[0,0,0],[.79,0,.2,0,0,0])])[0],.79-.725)
gap,_,_=union_gap(vehicle,[shape('box',[.2,.2,.2],[0,0,10,0,0,0])]);checks['vertical_overlap_gate']={'infinite_gap_when_no_vertical_overlap':math.isinf(gap),'passed':math.isinf(gap)}
rng=np.random.default_rng(9);errors=[]
for _ in range(25):
 b=shape('cylinder',[.2,1.7],[*rng.uniform(-3,3,3),*rng.uniform(-.5,.5,3)]);c=shape('box',[1.3,.8,.4],[*rng.uniform(-3,3,3),*rng.uniform(-.5,.5,3)]);errors.append(abs(projection_distance(b,c)[0]-projection_distance(c,b)[0]))
checks['random_tilt_distance_symmetry']={'maximum_error_m':max(errors),'passed':max(errors)<1e-7}
if a.urdf:
 actual,mass=urdf_primitives(a.urdf);checks['actual_urdf']={'collision_count':len(actual),'mass_kg':mass,'names':[s.name for s in actual],'passed':len(actual)==7}
result={'passed':all(c['passed'] for c in checks.values()),'scope':'Analytic geometry and symmetry checks only, not a vehicle experiment','checks':checks};path=Path(a.output);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)
