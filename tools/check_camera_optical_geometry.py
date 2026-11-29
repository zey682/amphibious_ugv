"""Compare rendered sensor poses, optical frames, and the actual camera solids."""
import argparse,hashlib,json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from check_sensor_mount_geometry import pose


def text_pose(text):
    values=[float(v) for v in (text or '0 0 0 0 0 0').split()]
    node=ET.Element('item');ET.SubElement(node,'origin',xyz=' '.join(map(str,values[:3])),rpy=' '.join(map(str,values[3:])))
    return pose(node)


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--sdf',required=True);p.add_argument('--output-dir',required=True);a=p.parse_args()
    urdf=Path(a.urdf);sdf=Path(a.sdf);raw=urdf.read_bytes();raw_sdf=sdf.read_bytes();root=ET.fromstring(raw);world=ET.fromstring(raw_sdf).find('world');model=world.find("model[@name='amphibious']");out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True)
    links={l.get('name'):l for l in root.findall('link')};joints={j.find('child').get('link'):j for j in root.findall('joint')};cache={'base_link':np.eye(4)}
    def link_pose(name):
        if name not in cache:
            j=joints[name];cache[name]=link_pose(j.find('parent').get('link'))@pose(j)
        return cache[name]
    camera_to_optical=np.array([[0,0,1],[-1,0,0],[0,-1,0]],dtype=float);rows=[]
    for g in root.findall('gazebo'):
        sensor=g.find('sensor')
        if sensor is None or sensor.get('type') not in ['camera','rgbd_camera']:continue
        name=sensor.get('name');link_name=g.get('reference');sensor_local=text_pose(sensor.findtext('pose'));optical_local=pose(joints[name+'_optical']);housing=links[link_name].find("visual[@name='housing']");lens=links[link_name].find("visual[@name='lens']")
        half_x=float(housing.find('geometry/box').get('size').split()[0])/2;housing_origin=pose(housing);housing_front=float(housing_origin[0,3]+half_x)
        lens_pose=pose(lens);cylinder=lens.find('geometry/cylinder');axis=lens_pose[:3,2];radius=float(cylinder.get('radius'));half_length=float(cylinder.get('length'))/2
        lens_front=float(lens_pose[0,3]+radius*np.sqrt(max(0.,1-axis[0]**2))+half_length*abs(axis[0]));origin=optical_local[:3,3]
        translation_error=float(np.linalg.norm(sensor_local[:3,3]-origin));rotation_error=float(np.linalg.norm(optical_local[:3,:3]-sensor_local[:3,:3]@camera_to_optical))
        actual_parent=None;actual_sensor=None
        for link in model.findall('link'):
            candidate=link.find(f"sensor[@name='{name}']")
            if candidate is not None:actual_parent=link;actual_sensor=candidate;break
        if actual_sensor is None:raise ValueError('Missing rendered SDF sensor '+name)
        sdf_pose=text_pose(actual_parent.findtext('pose'))@text_pose(actual_sensor.findtext('pose'));expected=link_pose(link_name)@sensor_local
        sdf_position_error=float(np.linalg.norm(sdf_pose[:3,3]-expected[:3,3]));sdf_rotation_error=float(np.linalg.norm(sdf_pose[:3,:3]-expected[:3,:3]));clearance=float(origin[0]-max(housing_front,lens_front))
        passed=translation_error<1e-8 and rotation_error<1e-8 and sdf_position_error<1e-6 and sdf_rotation_error<1e-5 and clearance>0
        rows.append({'name':name,'type':sensor.get('type'),'camera_frame_sensor_origin_m':sensor_local[:3,3].tolist(),'camera_frame_optical_origin_m':origin.tolist(),'housing_front_x_m':housing_front,'lens_front_x_m':lens_front,'origin_ahead_of_camera_front_m':clearance,'sensor_optical_origin_error_m':translation_error,'optical_basis_rotation_error_frobenius':rotation_error,'converted_sdf_parent_link':actual_parent.get('name'),'converted_sdf_position_error_m':sdf_position_error,'converted_sdf_rotation_error_frobenius':sdf_rotation_error,'passed':passed})
    result={'method':'Actual expanded URDF visual primitives, optical joints and sensor pose compared with converted SDF sensor pose. This is a geometry/frame consistency check, not image-quality validation.','converted_sdf_tolerances':{'position_m':1e-6,'rotation_frobenius':1e-5,'reason':'Gazebo SDF conversion serializes composed RPY to about six significant digits; exact URDF sensor/optical equality still uses 1e-8.'},'urdf_sha256':hashlib.sha256(raw).hexdigest(),'sdf_sha256':hashlib.sha256(raw_sdf).hexdigest(),'cameras':rows,'passed':len(rows)==10 and all(r['passed'] for r in rows)}
    (out/'optical_geometry_check.json').write_text(json.dumps(result,indent=2));(out/'checked_amphibious.urdf').write_bytes(raw)
    for r in rows:print(r['name'],'PASS' if r['passed'] else 'FAIL','clearance_mm=',round(r['origin_ahead_of_camera_front_m']*1000,6),'SDF_error_m=',r['converted_sdf_position_error_m'])
    print('ALL:',result['passed']);return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
