"""Load the pinned tree visuals and simplify their trunk collisions."""
from pathlib import Path
import copy,math,json
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'third_party/scene_assets'
ASSETS=ROOT/'src/amphibious_gazebo/assets'

def _text(parent,tag,value):
    node=ET.SubElement(parent,tag);node.text=str(value);return node

def _local_path(text,directory):
    if '/files/' in text:return str(directory/text.split('/files/',1)[1])
    if text.startswith('model://'):return str(directory/'/'.join(text.split('/')[3:]))
    if text.startswith(('meshes/','materials/')):return str(directory/text)
    return text

def _rewrite_resources(element,directory):
    for node in element.iter():
        if node.text and node.tag in ['uri','albedo_map','normal_map','roughness_map','diffuse','vertex','fragment','value']:
            node.text=_local_path(node.text.strip(),directory)
    # Classic material scripts are not needed when the model has explicit PBR maps.
    for material in element.iter('material'):
        script=material.find('script')
        if script is not None:material.remove(script)

def _box_collision(link,name,position,size):
    collision=ET.SubElement(link,'collision',name=name);_text(collision,'pose',' '.join(map(str,position))+ ' 0 0 0');geometry=ET.SubElement(collision,'geometry');_text(ET.SubElement(geometry,'box'),'size',' '.join(map(str,size)))

def fuel_mesh(world,directory,name,pose,scale,collision_box=None,trunk=False):
    folder=SOURCE/directory;model=copy.deepcopy(ET.parse(folder/'model.sdf').getroot().find('model'));model.set('name',name)
    old=model.find('pose')
    if old is not None:model.remove(old)
    _text(model,'pose',' '.join(map(str,pose)));_rewrite_resources(model,folder)
    if directory=='Apartment':
        source_dae=folder/'meshes/apartment.dae';tree=ET.parse(source_dae)
        ET.register_namespace('', 'http://www.collada.org/2005/11/COLLADASchema')
        for image in tree.getroot().findall('.//{*}library_images/{*}image/{*}init_from'):
            image.text=str(folder/'materials/textures'/Path(image.text).name)
        local_dae=ROOT/'generated/apartment_local.dae';tree.write(local_dae,encoding='utf-8',xml_declaration=True)
        for uri in model.findall('.//mesh/uri'):uri.text=str(local_dae)
    for link in model.findall('link'):
        for c in list(link.findall('collision')):link.remove(c)
        for mesh in link.findall('.//mesh'):
            existing=mesh.find('scale')
            if existing is None:_text(mesh,'scale',' '.join(map(str,scale)))
            else:existing.text=' '.join(str(float(v)*s) for v,s in zip(existing.text.split(),scale))
        for local_pose in link.findall('visual/pose'):
            values=list(map(float,local_pose.text.split()));local_pose.text=' '.join(map(str,[values[i]*scale[i] for i in range(3)]+values[3:]))
        if trunk:
            col=ET.SubElement(link,'collision',name='trunk');_text(col,'pose',f'0 0 {1.8*scale[2]} 0 0 0');g=ET.SubElement(col,'geometry');c=ET.SubElement(g,'cylinder');_text(c,'radius',.16*scale[0]);_text(c,'length',3.6*scale[2])
    if collision_box:
        _box_collision(model.find('link'),'simplified_collision',[0,0,collision_box[2]/2],collision_box)
    world.append(model);return model

