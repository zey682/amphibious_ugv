"""Continuous box/cylinder projection support and convex horizontal distance."""
import math
import xml.etree.ElementTree as ET
import numpy as np


def pose_matrix(values):
    x,y,z,roll,pitch,yaw=values;cr,sr,cp,sp,cy,sy=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    m=np.eye(4);m[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]];m[:3,3]=[x,y,z];return m


def urdf_origin(element):
    if element is None:return np.eye(4)
    return pose_matrix(list(map(float,element.get('xyz','0 0 0').split()))+list(map(float,element.get('rpy','0 0 0').split())))


def sdf_pose(element):
    return pose_matrix(list(map(float,element.text.split()))) if element is not None and element.text else np.eye(4)


class Primitive:
    def __init__(self,name,kind,dimensions,local):self.name=name;self.kind=kind;self.dimensions=tuple(dimensions);self.local=local
    def world(self,parent):return ProjectedShape(self,parent@self.local)


class ProjectedShape:
    def __init__(self,primitive,matrix):
        self.primitive=primitive;self.name=primitive.name;self.c=tuple(matrix[:3,3]);self.r=tuple(float(v) for v in matrix[:3,:3].ravel());self.kind=primitive.kind
        if self.kind=='box':
            self.h=tuple(d/2 for d in primitive.dimensions);self.bound=math.sqrt(sum(v*v for v in self.h));extent=sum(abs(self.r[6+i])*self.h[i] for i in range(3))
        else:
            self.radius,self.half_length=primitive.dimensions[0],primitive.dimensions[1]/2;self.bound=math.hypot(self.radius,self.half_length);extent=self.radius*math.hypot(self.r[6],self.r[7])+self.half_length*abs(self.r[8])
        self.zmin,self.zmax=self.c[2]-extent,self.c[2]+extent
    def support(self,direction):
        dx,dy=direction;r=self.r;lx=r[0]*dx+r[3]*dy;ly=r[1]*dx+r[4]*dy;lz=r[2]*dx+r[5]*dy
        if self.kind=='box':
            x=self.h[0] if lx>0 else -self.h[0] if lx<0 else 0.;y=self.h[1] if ly>0 else -self.h[1] if ly<0 else 0.;z=self.h[2] if lz>0 else -self.h[2] if lz<0 else 0.
        else:
            norm=math.hypot(lx,ly);x=self.radius*lx/norm if norm>1e-15 else 0.;y=self.radius*ly/norm if norm>1e-15 else 0.;z=self.half_length if lz>0 else -self.half_length if lz<0 else 0.
        return (self.c[0]+r[0]*x+r[1]*y+r[2]*z,self.c[1]+r[3]*x+r[4]*y+r[5]*z)


def segment_nearest(a,b):
    dx,dy=b[0]-a[0],b[1]-a[1];norm=dx*dx+dy*dy
    if norm<1e-24:return a,[a]
    fraction=max(0.,min(1.,-(a[0]*dx+a[1]*dy)/norm))
    if fraction<=0:return a,[a]
    if fraction>=1:return b,[b]
    return (a[0]+fraction*dx,a[1]+fraction*dy),[a,b]


def closest_simplex(vertices):
    if len(vertices)==1:return vertices[0],vertices,False
    if len(vertices)==2:
        q,subset=segment_nearest(*vertices);return q,subset,False
    a,b,c=vertices
    cross=lambda p,q:p[0]*q[1]-p[1]*q[0]
    area=cross((b[0]-a[0],b[1]-a[1]),(c[0]-a[0],c[1]-a[1]))
    if abs(area)>1e-20:
        weights=[cross(b,c)/area,cross(c,a)/area,cross(a,b)/area]
        if min(weights)>=-1e-12:return (0.,0.),vertices,True
    candidates=[segment_nearest(a,b),segment_nearest(b,c),segment_nearest(c,a)];q,subset=min(candidates,key=lambda pair:pair[0][0]**2+pair[0][1]**2);return q,subset,False


def projection_distance(a,b):
    """GJK distance using analytic support; no polygon/cylinder sampling."""
    def support(d):
        x=a.support(d);y=b.support((-d[0],-d[1]));return x[0]-y[0],x[1]-y[1]
    direction=(b.c[0]-a.c[0],b.c[1]-a.c[1])
    if math.hypot(*direction)<1e-10:direction=(1.,0.)
    vertices=[support(direction)];q=vertices[0]
    for _ in range(100):
        norm=q[0]*q[0]+q[1]*q[1]
        if norm<1e-18:return 0.,True
        point=support((-q[0],-q[1]));gap=norm-(q[0]*point[0]+q[1]*point[1])
        if gap<=1e-11*max(1.,norm):return math.sqrt(norm),False
        if any(math.dist(point,v)<1e-12 for v in vertices):return math.sqrt(norm),False
        q,vertices,inside=closest_simplex(vertices+[point])
        if inside:return 0.,True
    raise RuntimeError('Projected convex distance did not converge')


def union_gap(vehicle,obstacles):
    best=float('inf');nearest=None;overlap=False
    pairs=[]
    for a in vehicle:
        for b in obstacles:
            if a.zmax<b.zmin or b.zmax<a.zmin:continue
            lower=max(0.,math.hypot(a.c[0]-b.c[0],a.c[1]-b.c[1])-a.bound-b.bound);pairs.append((lower,a,b))
    for lower,a,b in sorted(pairs,key=lambda pair:pair[0]):
        if lower>best:continue
        distance,intersects=projection_distance(a,b)
        if distance<best:best=distance;nearest=[a.name,b.name];overlap=intersects
        if best==0:break
    return best,nearest,overlap


def urdf_primitives(path):
    root=ET.parse(path).getroot();parents={j.find('child').get('link'):(j.find('parent').get('link'),urdf_origin(j.find('origin')),j.get('type')) for j in root.findall('joint')};frames={'base_link':np.eye(4)}
    def frame(name):
        if name not in frames:
            parent,local,kind=parents[name]
            if kind!='fixed':raise ValueError('Need actual joint state for non-fixed collision link '+name)
            frames[name]=frame(parent)@local
        return frames[name]
    output=[]
    for link in root.findall('link'):
        for index,collision in enumerate(link.findall('collision')):
            geometry=collision.find('geometry');box,cylinder=geometry.find('box'),geometry.find('cylinder');name=link.get('name')+'/'+collision.get('name',str(index));local=frame(link.get('name'))@urdf_origin(collision.find('origin'))
            if box is not None:output.append(Primitive(name,'box',list(map(float,box.get('size').split())),local))
            elif cylinder is not None:output.append(Primitive(name,'cylinder',[float(cylinder.get('radius')),float(cylinder.get('length'))],local))
            else:raise ValueError('Unsupported actual vehicle collision geometry: '+name)
    return output,sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))


def sdf_obstacles(path):
    world=ET.parse(path).getroot().find('world');output={}
    for model in world.findall('model'):
        name=model.get('name')
        if not (name.startswith('floating_log_') or name=='urban_cone'):continue
        dynamic=name.startswith('floating_log_');shapes=[];topics=[]
        for link in model.findall('link'):
            for index,collision in enumerate(link.findall('collision')):
                g=collision.find('geometry');cylinder,box=g.find('cylinder'),g.find('box');local=sdf_pose(collision.find('pose'))
                if not dynamic:local=sdf_pose(link.find('pose'))@local
                label=name+'/'+link.get('name')+'/'+collision.get('name',str(index))
                if cylinder is not None:shapes.append(Primitive(label,'cylinder',[float(cylinder.findtext('radius')),float(cylinder.findtext('length'))],local))
                elif box is not None:shapes.append(Primitive(label,'box',list(map(float,box.findtext('size').split())),local))
                else:raise ValueError('Unsupported actual obstacle collision '+label)
            topics.extend(s.findtext('contact/topic') for s in link.findall("sensor[@type='contact']"))
        output[name]={'dynamic':dynamic,'initial':sdf_pose(model.find('pose')),'shapes':shapes,'contact_gazebo_topics':topics}
    return output
