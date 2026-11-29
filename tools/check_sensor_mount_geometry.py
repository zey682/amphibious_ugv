"""Check URDF mount solids in base coordinates without reading a live TF tree."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np


def values(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def pose(element):
    origin=element.find('origin')
    matrix=np.eye(4)
    if origin is None:return matrix
    matrix[:3,3]=values(origin.get('xyz'),[0,0,0])
    r,p,y=values(origin.get('rpy'),[0,0,0])
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    matrix[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                   [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    return matrix


def contact(a,b,tolerance=1e-9):
    """Exact primitive tests for the mount shapes used by this assembly."""
    if a['kind']=='box' and b['kind']=='box':
        axes=[a['rotation'][:,i] for i in range(3)]+[b['rotation'][:,i] for i in range(3)]
        axes += [np.cross(a['rotation'][:,i],b['rotation'][:,j]) for i in range(3) for j in range(3)]
        margins=[]
        for axis in axes:
            norm=np.linalg.norm(axis)
            if norm<1e-10:continue
            axis=axis/norm
            ra=float(np.sum(np.abs(a['rotation'].T@axis)*a['half_size']))
            rb=float(np.sum(np.abs(b['rotation'].T@axis)*b['half_size']))
            margins.append(ra+rb-abs(float((b['center']-a['center'])@axis)))
        return {'intersects_or_touches':min(margins)>=-tolerance,'method':'Exact oriented-box separating-axis test, 15 candidate axes','minimum_axis_overlap_m':min(margins)}
    if a['kind']=='box' and b['kind']=='cylinder':return contact(b,a,tolerance)
    if a['kind']=='cylinder' and b['kind']=='box':
        if not np.allclose(np.abs(a['rotation'][:,2]),[0,0,1],atol=1e-10) or not np.allclose(b['rotation'],np.eye(3),atol=1e-10):
            raise ValueError('Cylinder-box test only supports the vertical, unrotated mount geometry')
        delta=np.abs(a['center'][:2]-b['center'][:2])-b['half_size'][:2]
        gap=float(np.linalg.norm(np.maximum(delta,0)))-a['radius']
        overlap=min(a['zmax'],b['zmax'])-max(a['zmin'],b['zmin'])
        return {'intersects_or_touches':gap<=tolerance and overlap>=-tolerance,'method':'Exact vertical cylinder versus axis-aligned box: disk/rectangle and z intervals','horizontal_gap_m':gap,'z_overlap_m':float(overlap)}
    if a['kind']=='cylinder' and b['kind']=='cylinder':
        if not all(np.allclose(np.abs(c['rotation'][:,2]),[0,0,1],atol=1e-10) for c in [a,b]):raise ValueError('Only vertical cylinders supported')
        gap=float(np.linalg.norm(a['center'][:2]-b['center'][:2]))-a['radius']-b['radius']
        overlap=min(a['zmax'],b['zmax'])-max(a['zmin'],b['zmin'])
        return {'intersects_or_touches':gap<=tolerance and overlap>=-tolerance,'method':'Exact parallel vertical cylinders: disk overlap and z intervals','horizontal_gap_m':gap,'z_overlap_m':float(overlap)}
    raise ValueError('Unsupported geometry pair')


def describe(item):
    return {'link':item['link'],'visual':item['visual'],'kind':item['kind'],'center_xyz_m':item['center'].tolist(),'aabb_min_xyz_m':item['aabb_min'].tolist(),'aabb_max_xyz_m':item['aabb_max'].tolist(),'z_range_m':[item['zmin'],item['zmax']]}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--urdf',required=True);parser.add_argument('--output-dir',required=True);a=parser.parse_args()
    path=Path(a.urdf);raw=path.read_bytes();robot=ET.fromstring(raw);out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True)
    links={link.get('name'):link for link in robot.findall('link')};parents={joint.find('child').get('link'):joint for joint in robot.findall('joint')}
    transform_cache={'base_link':np.eye(4)}
    def link_transform(name):
        if name not in transform_cache:
            joint=parents[name]
            if joint.get('type')!='fixed':raise ValueError('Mount chain must be fixed: '+name)
            transform_cache[name]=link_transform(joint.find('parent').get('link'))@pose(joint)
        return transform_cache[name]
    def solid(link_name,visual_name=None):
        candidates=links[link_name].findall('visual')
        element=next(v for v in candidates if v.get('name')==visual_name) if visual_name else candidates[0]
        geometry=element.find('geometry');world=link_transform(link_name)@pose(element);rotation=world[:3,:3];center=world[:3,3]
        item={'link':link_name,'visual':element.get('name'),'rotation':rotation,'center':center}
        if geometry.find('box') is not None:
            size=values(geometry.find('box').get('size'),[0,0,0]);half=size/2;extent=np.abs(rotation)@half;item.update(kind='box',half_size=half)
        elif geometry.find('cylinder') is not None:
            cylinder=geometry.find('cylinder');radius=float(cylinder.get('radius'));length=float(cylinder.get('length'));axis=rotation[:,2]
            extent=radius*np.sqrt(np.maximum(0,1-axis**2))+length/2*np.abs(axis);item.update(kind='cylinder',radius=radius,length=length)
        else:raise ValueError('Mount check requires box/cylinder solids')
        item.update(aabb_min=center-extent,aabb_max=center+extent,zmin=float(center[2]-extent[2]),zmax=float(center[2]+extent[2]))
        return item
    deck=solid('base_link','sensor_deck');definitions=robot.findall('.//sensor');ordinary=[item.get('name') for item in definitions if item.get('type')=='camera'];rgbd=[item.get('name') for item in definitions if item.get('type')=='rgbd_camera'];names=sorted(ordinary)+sorted(rgbd);cameras=[]
    for name in names:
        plate=solid(name+'_support','base_plate');post=solid(name+'_support','post');bracket=solid(name+'_support','camera_bracket');housing=solid(name+'_link','housing')
        chain=[('deck_to_base_plate',deck,plate),('base_plate_to_post',plate,post),('post_to_bracket',post,bracket),('bracket_to_housing',bracket,housing)]
        checks={label:contact(first,second) for label,first,second in chain}
        base_inside_deck=bool(plate['zmin']>=deck['zmin']-1e-9 and plate['zmin']<=deck['zmax']+1e-9)
        cameras.append({'name':name,'type':'RGB-D' if name in rgbd else 'RGB','support_base_bottom_inside_deck_height':base_inside_deck,'parts':{label:describe(item) for label,item in [('base_plate',plate),('post',post),('bracket',bracket),('housing',housing)]},'contacts':checks,'passed':base_inside_deck and all(c['intersects_or_touches'] for c in checks.values()),'geometry_is_visual':True,'separate_collision_count':len(links[name+'_support'].findall('collision'))})
    foot=solid('lidar_mast','foot');mast=solid('lidar_mast','mast');lidar=solid('lidar_link')
    lidar_checks={name:contact(first,second) for name,first,second in [('deck_to_foot',deck,foot),('foot_to_mast',foot,mast),('mast_to_lidar_housing',mast,lidar)]}
    chassis=links['base_link'].find("visual[@name='chassis']");mesh=chassis.find('geometry/mesh');mesh_scale=values(mesh.get('scale'),[1,1,1])
    root=Path(__file__).resolve().parents[1];source=root/'third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1/meshes/Titan_Visual.dae';installed=root/'src/amphibious_description/meshes/ozbot_chassis.dae'
    result={'input_urdf':str(path),'urdf_sha256':hashlib.sha256(raw).hexdigest(),'measurement_frame':'base_link; fixed joints and each visual origin applied, not a TF-only check','tolerance_m':1e-9,'method':'Box-box exact SAT; vertical cylinder-box and cylinder-cylinder analytic geometry; AABBs reported as inspection aids','deck':describe(deck),'cameras':cameras,'ordinary_rgb_count':len(ordinary),'rgbd_count':len(rgbd),'lidar_sensor_count':sum(item.get('type')=='gpu_lidar' for item in definitions),'lidar_vertical_samples':[int(item.findtext('lidar/scan/vertical/samples')) for item in definitions if item.get('type')=='gpu_lidar'],'lidar':{'parts':{name:describe(item) for name,item in [('foot',foot),('mast',mast),('housing',lidar)]},'contacts':lidar_checks,'passed':all(c['intersects_or_touches'] for c in lidar_checks.values())},'chassis':{'mesh':mesh.get('filename'),'scale':mesh_scale.tolist(),'uniform_scale':bool(np.allclose(mesh_scale,mesh_scale[0])),'origin_xyz_m':values(chassis.find('origin').get('xyz'),[0,0,0]).tolist(),'mesh_byte_identical_to_public_source':installed.read_bytes()==source.read_bytes(),'sha256':hashlib.sha256(installed.read_bytes()).hexdigest()},'scope':'Visual solid connectivity and fixed assembly only. Mounts do not have independent collision bodies, compliance or strength validation. No simulation or main URDF was changed.'}
    if 'gnss_link' in links:
        antenna=solid('gnss_link','antenna');stand=solid('gnss_link','stand')
        gnss_checks={'deck_to_stand':contact(deck,stand),'stand_to_antenna':contact(stand,antenna)}
        result['gnss']={'parts':{'stand':describe(stand),'antenna':describe(antenna)},'contacts':gnss_checks,'passed':all(c['intersects_or_touches'] for c in gnss_checks.values())}
    result['passed']=result.get('gnss',{'passed':True})['passed'] and len(ordinary)==8 and len(rgbd)==2 and result['lidar_vertical_samples']==[128] and all(c['passed'] for c in cameras) and result['lidar']['passed'] and result['chassis']['uniform_scale'] and result['chassis']['mesh_byte_identical_to_public_source']
    (out/'checked_amphibious.urdf').write_bytes(raw);(out/'mount_geometry_check.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print('URDF SHA256:',result['urdf_sha256']);print('Deck height:',deck['zmin'],deck['zmax'])
    for c in cameras:
        z=c['parts'];print(c['name'],'PASS' if c['passed'] else 'FAIL','plate bottom',z['base_plate']['z_range_m'][0],'post',z['post']['z_range_m'],'bracket',z['bracket']['z_range_m'],'housing',z['housing']['z_range_m'])
    print('Lidar:',result['lidar']['passed'],lidar_checks);print('Chassis original bytes/uniform scale:',result['chassis']['mesh_byte_identical_to_public_source'],result['chassis']['uniform_scale']);print('GNSS mount:',result.get('gnss',{}).get('passed','not in this URDF'));print('ALL CHECKS:',result['passed'])
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
