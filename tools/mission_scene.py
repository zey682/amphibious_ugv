"""Build one connected muddy-bank / river / city reconnaissance environment.

The urban block follows the public OSRF citysim road grid and places original
Gazebo model-database meshes at its reduced, translated building coordinates.
Terrain and river-bank geometry are generated locally; neither is a flat pad
inserted beneath the vehicle. The function only adds scenery and collision
geometry. Vehicle control and floating-body forces are separate systems.
"""
from pathlib import Path
import copy
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'third_party/mission_assets'
CITYSIM = ROOT / 'third_party/citysim'
OLD_SOURCE = ROOT / 'third_party/scene_assets'
ASSETS = ROOT / 'src/amphibious_gazebo/assets/mission'
GROUND_Z = .45
WATER_Z = .35
CITY_SCALE = .45
CITY_X = 55.


def text(parent, tag, value):
    item = ET.SubElement(parent, tag)
    item.text = str(value)
    return item


def bank_offset(y):
    return .35 * math.sin(y * .27) + .20 * math.cos(y * .51)


def terrain_height(x, y):
    """Continuous banks; the designated approach remains below 12 degrees."""
    u = x - bank_offset(y)
    if u < 0:
        base = GROUND_Z
    elif u < 8:
        base = GROUND_Z - .5 * (1 - math.cos(u / 8 * math.pi))
    elif u < 18:
        base = -.55
    elif u < 26:
        base = -.55 + .5 * (1 - math.cos((u - 18) / 8 * math.pi))
    else:
        base = GROUND_Z
    # Rolling dirt exists on both banks, with a real but passable central route.
    west = math.exp(-((x + 10) / 11) ** 4)
    bank_blend = max(0., min(1., (x-26)/3))
    bank_blend = bank_blend*bank_blend*(3-2*bank_blend)
    east = math.exp(-((x - 29) / 5.7) ** 4) * max(0., min(1., (32-x)/3)) * bank_blend
    corridor = .45 + .55 * min(1., abs(y) / 7)
    undulation = (.17 * math.sin(.62 * x + .12 * y) * math.cos(.34 * y)
                  + .10 * math.sin(1.11 * x + .32 * y)) * corridor
    outer_bank = min(1., max(0., (abs(y)-3)/12))
    bluff = .9*outer_bank*(.55+.45*math.sin(.14*x+.2*y))
    return base + (west + east) * (undulation+bluff)


def _mesh_files(stem, vertices, faces, uv):
    """Write matching COLLADA textured visual and binary STL collision meshes."""
    ASSETS.mkdir(parents=True, exist_ok=True)
    positions = ' '.join(f'{c:.6f}' for v in vertices for c in v)
    texcoords = ' '.join(f'{c:.6f}' for pair in uv for c in pair)
    indices = ' '.join(f'{i} {i} {i}' for face in faces for i in face)
    vertex_normals = [[0.,0.,0.] for _ in vertices]
    for ia, ib, ic in faces:
        va,vb,vc=vertices[ia],vertices[ib],vertices[ic]
        ab=[vb[i]-va[i] for i in range(3)];ac=[vc[i]-va[i] for i in range(3)]
        n=[ab[1]*ac[2]-ab[2]*ac[1],ab[2]*ac[0]-ab[0]*ac[2],ab[0]*ac[1]-ab[1]*ac[0]]
        for index in [ia,ib,ic]:
            for i in range(3):vertex_normals[index][i]+=n[i]
    normal_values=[]
    for n in vertex_normals:
        norm=math.sqrt(sum(v*v for v in n)) or 1.
        normal_values.extend(v/norm for v in n)
    normals=' '.join(f'{v:.6f}' for v in normal_values)
    dae = f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_effects><effect id="surface-effect"><profile_COMMON><technique sid="common"><lambert><diffuse><color>1 1 1 1</color></diffuse></lambert></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="surface-material" name="Surface"><instance_effect url="#surface-effect"/></material></library_materials>
<library_geometries><geometry id="mesh"><mesh>
<source id="positions"><float_array id="positions-array" count="{len(vertices)*3}">{positions}</float_array><technique_common><accessor source="#positions-array" count="{len(vertices)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="uv"><float_array id="uv-array" count="{len(uv)*2}">{texcoords}</float_array><technique_common><accessor source="#uv-array" count="{len(uv)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
<source id="normals"><float_array id="normals-array" count="{len(vertices)*3}">{normals}</float_array><technique_common><accessor source="#normals-array" count="{len(vertices)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>
<triangles count="{len(faces)}" material="surface"><input semantic="VERTEX" source="#vertices" offset="0"/><input semantic="NORMAL" source="#normals" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>{indices}</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node><instance_geometry url="#mesh"><bind_material><technique_common><instance_material symbol="surface" target="#surface-material"><bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>'''
    dae_path = ASSETS / (stem + '.dae')
    dae_path.write_text(dae)
    stl_path = ASSETS / (stem + '.stl')
    with stl_path.open('wb') as stream:
        stream.write(b'Connected reconnaissance terrain'.ljust(80, b' '))
        stream.write(struct.pack('<I', len(faces)))
        for a, b, c in faces:
            va, vb, vc = vertices[a], vertices[b], vertices[c]
            ab, ac = [vb[i]-va[i] for i in range(3)], [vc[i]-va[i] for i in range(3)]
            n = [ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2], ab[0]*ac[1]-ab[1]*ac[0]]
            norm = math.sqrt(sum(v*v for v in n)) or 1.
            stream.write(struct.pack('<12fH', *[v/norm for v in n], *va, *vb, *vc, 0))
    return dae_path, stl_path


def prepare_geometry():
    vertices, faces, uv = [], [], []
    nx, ny = 225, 145
    for j in range(ny):
        y = -80 + 160*j/(ny-1)
        for i in range(nx):
            x = -60 + 170*i/(nx-1)
            vertices.append((x, y, terrain_height(x, y)))
            uv.append((x/3, y/3))
    for j in range(ny-1):
        for i in range(nx-1):
            a = j*nx+i
            faces.extend([(a, a+1, a+nx), (a+1, a+nx+1, a+nx)])
    terrain = _mesh_files('connected_terrain', vertices, faces, uv)
    # Curved shore line and shallow geometric ripples; water has no collision.
    vertices, faces, uv = [], [], []
    nx, ny = 89, 385
    shoreline = math.acos(.8) / math.pi * 8
    for j in range(ny):
        y = -80 + 160*j/(ny-1)
        offset = bank_offset(y)
        left, right = shoreline+offset, 26-shoreline+offset
        for i in range(nx):
            ratio = i/(nx-1)
            x = left + (right-left)*ratio
            ripple = (.019*math.sin(2.8*x+1.7*y)+.011*math.sin(-1.6*x+3.1*y))*math.sin(math.pi*ratio)
            vertices.append((x, y, WATER_Z+ripple))
            uv.append((ratio, (y+80)/160))
    for j in range(ny-1):
        for i in range(nx-1):
            a=j*nx+i
            faces.extend([(a,a+1,a+nx),(a+1,a+nx+1,a+nx)])
    water = _mesh_files('river_surface', vertices, faces, uv)
    return terrain, water


def prepare_water_materials():
    """Create shallow/deep color, short-wave normals and a CC0 sky cubemap."""
    import numpy as np
    from PIL import Image
    import cv2
    width,height=768,1536
    v,u=np.mgrid[0:height,0:width].astype(float)
    ratio=u/(width-1);world_y=v/(height-1)*160-80
    world_x=ratio*22.7+1.65
    # A shallow, silty bank gradually changes into the darker channel.
    depth=np.clip(np.sin(math.pi*ratio)*1.7,0,1)
    shallow=np.array([82.,111.,94.]);deep=np.array([29.,75.,83.])
    color=shallow[None,None,:]*(1-depth[:,:,None])+deep[None,None,:]*depth[:,:,None]
    variation=2.8*np.sin(2.6*world_x+1.4*world_y)+1.7*np.sin(-1.7*world_x+2.9*world_y)
    color=np.clip(color+variation[:,:,None],0,255).astype(np.uint8)
    Image.fromarray(color).save(ASSETS/'river_depth_color.png')
    # Normals describe sub-centimetre capillary ripples, independent of the
    # coarser 2cm geometric waves and of all vehicle/floating-body forces.
    a=6.1*world_x+2.3*world_y;b=-3.5*world_x+8.4*world_y
    dx=.008*6.1*np.cos(a)-.005*3.5*np.cos(b)
    dy=.008*2.3*np.cos(a)+.005*8.4*np.cos(b)
    n=np.stack((-dx,-dy,np.ones_like(dx)),axis=-1)
    n/=np.linalg.norm(n,axis=-1,keepdims=True)
    Image.fromarray(np.clip((n*.5+.5)*255,0,255).astype(np.uint8)).save(ASSETS/'river_ripple_normal.png')
    sky_file=SOURCE/'polyhaven/kloofendal_48d_partly_cloudy_puresky.hdr'
    sky=cv2.imread(str(sky_file),cv2.IMREAD_UNCHANGED)
    if sky is None:raise FileNotFoundError(sky_file)
    sky=cv2.cvtColor(sky,cv2.COLOR_BGR2RGB)
    mapped=np.maximum(sky,0);mapped=mapped/(1+mapped)
    mapped=np.power(mapped,1/2.2)
    size=256;s,t=np.meshgrid(np.linspace(-1,1,size),np.linspace(1,-1,size))
    directions=[(np.ones_like(s),t,-s),(-np.ones_like(s),t,s),
                (s,np.ones_like(s),-t),(s,-np.ones_like(s),t),
                (s,t,np.ones_like(s)),(-s,t,-np.ones_like(s))]
    faces=[]
    for coordinates in directions:
        d=np.stack(coordinates,axis=-1);d/=np.linalg.norm(d,axis=-1,keepdims=True)
        # Poly Haven HDRIs are equirectangular panoramas.
        xx=(np.arctan2(d[:,:,2],d[:,:,0])/(2*math.pi)+.5)*(sky.shape[1]-1)
        yy=(np.arccos(np.clip(d[:,:,1],-1,1))/math.pi)*(sky.shape[0]-1)
        rgb=cv2.remap(mapped,xx.astype(np.float32),yy.astype(np.float32),cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
        rgba=np.concatenate((np.clip(rgb*255,0,255).astype(np.uint8),np.full((size,size,1),255,np.uint8)),axis=-1)
        faces.append(rgba.tobytes())
    header=[124,0x100f,size,size,size*4,0,1]+[0]*11
    header += [32,0x41,0,32,0xff,0xff00,0xff0000,0xff000000]
    header += [0x1008,0xfe00,0,0,0]
    with (ASSETS/'river_sky_environment.dds').open('wb') as stream:
        stream.write(b'DDS '+struct.pack('<31I',*header))
        for face in faces:stream.write(face)
    (ASSETS/'water_material_processing.json').write_text(json.dumps({
        'sky_source':str(sky_file),'sky_license':'CC0','sky_sha256':hashlib.sha256(sky_file.read_bytes()).hexdigest(),
        'method':'Reinhard tone map and 6-face DDS cubemap sampling; analytical shallow/deep albedo and capillary normal map',
        'wave_loads':'Visual geometry and material only; no collision or wave force',
        'water_visual_visibility_flags':2,'recommended_gpu_lidar_visibility_mask':1},indent=2))


def _material(visual, color, albedo=None, normal=None, roughness=.85):
    old=visual.find('material')
    if old is not None:visual.remove(old)
    mat=ET.SubElement(visual,'material')
    text(mat,'ambient',color);text(mat,'diffuse',color)
    if albedo or normal:
        metal=ET.SubElement(ET.SubElement(mat,'pbr'),'metal')
        if albedo:text(metal,'albedo_map',albedo)
        if normal:text(metal,'normal_map',normal)
        text(metal,'roughness',roughness)
    return mat


def _static_mesh(world,name,visual_file,collision_file=None,albedo=None,normal=None,color='1 1 1 1'):
    model=ET.SubElement(world,'model',name=name);text(model,'static','true');link=ET.SubElement(model,'link',name='link')
    for kind,path in [('visual',visual_file)]+([('collision',collision_file)] if collision_file else []):
        obj=ET.SubElement(link,kind,name=kind);text(ET.SubElement(ET.SubElement(obj,'geometry'),'mesh'),'uri',path)
        if kind=='visual':_material(obj,color,albedo,normal)
    return model


def _resolve_uri(uri, folder):
    if '/files/' in uri:
        return folder / uri.split('/files/', 1)[1]
    if uri.startswith('file://'):
        return Path(uri[7:])
    if uri.startswith('model://'):
        parts=uri[len('model://'):].split('/',1)
        target=SOURCE/parts[0]
        if not target.exists():target=OLD_SOURCE/parts[0]
        return target/(parts[1] if len(parts)>1 else '')
    return folder/uri


def imported_model(world,asset,name,pose,scale):
    folder=SOURCE/asset
    if not (folder/'model.sdf').exists():raise FileNotFoundError(folder/'model.sdf')
    model=copy.deepcopy(ET.parse(folder/'model.sdf').getroot().find('model'));model.set('name',name)
    for plugin in list(model.findall('plugin')):model.remove(plugin)
    static=model.find('static')
    if static is None:static=text(model,'static','true')
    static.text='true'
    model_pose=model.find('pose')
    if model_pose is not None:model.remove(model_pose)
    text(model,'pose',' '.join(str(v) for v in pose))
    # Scale explicit link/visual/collision positions and geometry consistently.
    for item in model.iter():
        if item.tag=='pose' and item is not model.find('pose') and item.text:
            values=list(map(float,item.text.split()));item.text=' '.join(map(str,[v*scale for v in values[:3]]+values[3:]))
        elif item.tag in ['size','radii'] and item.text:
            item.text=' '.join(str(float(v)*scale) for v in item.text.split())
        elif item.tag in ['radius','length'] and item.text:item.text=str(float(item.text)*scale)
    for mesh in model.findall('.//mesh'):
        uri=mesh.find('uri');source=_resolve_uri(uri.text.strip(),folder)
        if source.suffix.lower()=='.dae':
            target=ASSETS/(asset+'_'+source.stem+'.dae')
            tree=ET.parse(source);ET.register_namespace('','http://www.collada.org/2005/11/COLLADASchema')
            for init in tree.getroot().findall('.//{*}library_images/{*}image/{*}init_from'):
                candidate=folder/'materials/textures'/Path(init.text.replace('\\','/')).name
                if candidate.exists():init.text=str(candidate)
            tree.write(target,encoding='utf-8',xml_declaration=True)
            uri.text=str(target)
        elif source.suffix.lower()=='.obj':
            target=ASSETS/(asset+'.obj');lines=[]
            for line in source.read_text().splitlines():
                if line.startswith('mtllib '):
                    source_mtl=source.parent/line.split(maxsplit=1)[1]
                    target_mtl=ASSETS/(asset+'.mtl');material_lines=[]
                    for item in source_mtl.read_text().splitlines():
                        fields=item.split(maxsplit=1)
                        if len(fields)==2 and fields[0].lower() in ['map_kd','map_ka','map_ks','map_bump','bump']:
                            candidate=folder/'materials/textures'/Path(fields[1]).name
                            item=fields[0]+' '+str(candidate)
                        material_lines.append(item)
                    target_mtl.write_text('\n'.join(material_lines)+'\n')
                    line='mtllib '+target_mtl.name
                lines.append(line)
            target.write_text('\n'.join(lines)+'\n');uri.text=str(target)
        else:uri.text=str(source)
        size=mesh.find('scale')
        if size is None:text(mesh,'scale',f'{scale} {scale} {scale}')
        else:size.text=' '.join(str(float(v)*scale) for v in size.text.split())
    for visual in model.findall('.//visual'):
        material=visual.find('material')
        if material is not None:
            script=material.find('script')
            if script is not None:
                material.remove(script)
                diffuse=next((p for p in (folder/'materials/textures').glob('*') if 'diffuse' in p.stem.lower()),None)
                if diffuse:_material(visual,'1 1 1 1',diffuse)
    world.append(model)
    return model


def _cylinder(world,name,position,radius,length,color,rotation=(0,0,0),static=True,mass=1):
    model=ET.SubElement(world,'model',name=name);text(model,'static',str(static).lower());text(model,'pose',' '.join(map(str,(*position,*rotation))));link=ET.SubElement(model,'link',name='body')
    if not static:
        inertial=ET.SubElement(link,'inertial');text(inertial,'mass',mass);inertia=ET.SubElement(inertial,'inertia')
        for key,val in [('ixx',mass*(3*radius*radius+length*length)/12),('iyy',mass*(3*radius*radius+length*length)/12),('izz',mass*radius*radius/2),('ixy',0),('ixz',0),('iyz',0)]:text(inertia,key,val)
    for kind in ['visual','collision']:
        obj=ET.SubElement(link,kind,name=kind);shape=ET.SubElement(ET.SubElement(obj,'geometry'),'cylinder');text(shape,'radius',radius);text(shape,'length',length)
        if kind=='visual':_material(obj,color)
    return model


def _road(box,name,x,y,length,width,yaw=0):
    model=box(name,[x,y,GROUND_Z+.006,0,0,yaw],[length,width,.012],'.16 .17 .18 1',False)
    _material(model.find('link/visual'),'1 1 1 1',ROOT/'src/amphibious_gazebo/assets/asphalt.png')
    for side in [-1,1]:
        box(name+'_edge_'+str(side),[x-side*(width/2-.15)*math.sin(yaw),y+side*(width/2-.15)*math.cos(yaw),GROUND_Z+.015,0,0,yaw],[length,.045,.008],'.84 .84 .76 1',False)
    return model


def _city(world,box):
    source=ET.parse(CITYSIM/'worlds/simple_city.world').getroot().find('world')
    allowed={'law_office','salon','thrift_shop','post_office','house_1','house_2','house_3','fast_food','grocery_store','police_station','lamp_post','stop_sign','construction_cone','hatchback','pickup','fire_hydrant','postbox'}
    chosen=[]
    for include in source.findall('include'):
        asset=include.findtext('uri','').replace('model://','')
        values=list(map(float,include.findtext('pose','0 0 0 0 0 0').split()))
        if asset not in allowed or not (-41<=values[0]<=44 and -40<=values[1]<=42):continue
        # The 7m-wide original streets become 3.3m wide, suitable for a 1.18m vehicle.
        pose=[CITY_X+values[0]*CITY_SCALE,values[1]*CITY_SCALE,GROUND_Z+(values[2]-5.01)*CITY_SCALE,*values[3:]]
        imported_model(world,asset,'citysim_'+include.findtext('name'),pose,CITY_SCALE)
        chosen.append({'asset':asset,'source_pose':values,'world_pose':pose,'scale':CITY_SCALE})
    # These are the same continuous street axes as the source city's road grid.
    for y in [-20.25,0,20.25]:_road(box,'city_main_'+str(y),56.0,y,42.,3.78)
    for x in [34.75,48.25,75.25]:_road(box,'city_cross_'+str(x),x,0,44.,3.33,math.pi/2)
    _road(box,'city_approach',34.5,0,5.8,3.8)
    # Pavements follow the mature block layout; deliberate drive-through gaps remain.
    for y0,y1 in [(-18.3,-2.0),(2.0,18.3)]:
        for x0,x1 in [(36.7,46.4),(50.1,73.4)]:
            for x in [x0,x1]:box(f'sidewalk_x_{x}_{y0}',[x,(y0+y1)/2,GROUND_Z+.055,0,0,0],[.5,y1-y0,.11],'.47 .47 .43 1',True)
            for y in [y0,y1]:box(f'sidewalk_y_{x0}_{y}',[(x0+x1)/2,y,GROUND_Z+.055,0,0,0],[x1-x0,.5,.11],'.47 .47 .43 1',True)
    for x in [35,48,75]:
        for k in range(7):box(f'crosswalk_{x}_{k}',[x-1.1+k*.35,2.5,GROUND_Z+.018,0,0,0],[.16,1.0,.01],'.83 .83 .74 1',False)
    # A few full-size storefronts are moved farther from the route, rather than
    # shrinking every item into a toy diorama. Their meshes retain source materials.
    for index,(asset,x,y,yaw) in enumerate([('law_office',60,12,math.pi),('salon',66,12,math.pi),('house_2',43,-11,0),('house_3',66,-12,0)]):
        imported_model(world,asset,'district_landmark_'+str(index),[x,y,GROUND_Z,0,0,yaw],.65)
    return chosen


def populate_mission_scene(world,box):
    """Replace prior test-course scenery with the connected reconnaissance world."""
    for model in list(world.findall('model')):world.remove(model)
    terrain,water=prepare_geometry()
    prepare_water_materials()
    dirt=SOURCE/'polyhaven/brown_mud_02_Diffuse.jpg'
    dirt_normal=SOURCE/'polyhaven/brown_mud_02_nor_gl.jpg'
    _static_mesh(world,'rolling_muddy_banks',terrain[0],terrain[1],dirt,dirt_normal)
    water_model=_static_mesh(world,'curved_river',water[0],color='.07 .23 .25 1')
    visual=water_model.find('link/visual');text(visual,'transparency',.12);text(visual,'visibility_flags',2)
    mat=_material(visual,'1 1 1 1',albedo=ASSETS/'river_depth_color.png',normal=ASSETS/'river_ripple_normal.png',roughness=.13);text(mat,'specular','.85 .9 .92 1')
    metal=mat.find('pbr/metal');text(metal,'metalness',.02)
    # The broken bridge is offset from the selected river crossing and is visible
    # from both approaches. Only the bank-supported stubs remain above the water.
    for side,x,length in [('west',5.2,11.6),('east',20.8,11.6)]:
        box('broken_bridge_'+side,[x,8,1.30,0,.025 if side=='west' else -.025,0],[length,3.2,.28],'.34 .35 .34 1',True)
        for edge in [-1,1]:
            for step in range(6):
                px=x-length/2+step*length/5
                _cylinder(world,f'bridge_post_{side}_{edge}_{step}',[px,8+edge*1.48,1.78],.045,.8,'.24 .26 .25 1')
            box(f'bridge_rail_{side}_{edge}',[x,8+edge*1.48,2.10,0,0,0],[length,.06,.06],'.24 .26 .25 1',True)
    for x in [4.7,21.3]:box('bridge_pier_'+str(x),[x,8,.1,0,0,0],[.7,2.6,2.1],'.36 .36 .32 1',True)
    # Splintered ends and small shore debris show why the bridge is unusable.
    for i in range(6):box('broken_bridge_end_'+str(i),[10.6+(i%2)*4.8,7.0+(i//2)*.7,1.2,0,.2*(-1)**i,.10*i],[.9,.23,.16],'.28 .29 .26 1',True)
    floating=[]
    for index,(x,y,yaw,length,radius) in enumerate([(11.2,0,.75,2.7,.17),(15.2,2.7,-.5,2.2,.14),(13,-4.2,.25,2.8,.18)]):
        model=_cylinder(world,'floating_log_'+str(index),[x,y,.36],radius,length,'.22 .13 .065 1',(0,0,yaw),static=False,mass=18)
        # The root's floating-body system reads this declared configuration.
        plugin=ET.SubElement(model,'plugin',filename='libamphibious_floating_body.so',name='amphibious::FloatingBodySystem')
        text(plugin,'link','body');text(plugin,'radius',radius);text(plugin,'length',length);text(plugin,'mass',18);text(plugin,'water_level',WATER_Z);text(plugin,'water_bounds','.9 25.1 -36 36');text(plugin,'current','.01 0 0')
        body=model.find('link')
        for primitive in body.findall('visual')+body.findall('collision'):
            text(primitive,'pose',f'0 0 0 0 {math.pi/2} 0')
        inertia=body.find('inertial/inertia')
        inertia.find('ixx').text=str(18*radius*radius/2)
        inertia.find('iyy').text=inertia.find('izz').text=str(18*(3*radius*radius+length*length)/12)
        _material(body.find('visual'),'1 1 1 1',OLD_SOURCE/'Oak_tree/materials/textures/bark_diffuse.png')
        floating.append({'name':model.get('name'),'pose':[x,y,.36,0,0,yaw],'length':length,'radius':radius,'mass':18,'volume':math.pi*radius*radius*length})
    # Riverside woods and reeds frame the channel, leaving the route corridor open.
    from scene_assets import fuel_mesh
    for i in range(72):
        x=-28+(i*13.7)%110;y=(-1 if i%2 else 1)*(5.5+(i*7.1)%29)
        if 28<x<80 and abs(y)<23:continue
        h=terrain_height(x,y)
        if h<WATER_Z:continue
        scale=.85+.16*(i%4)
        fuel_mesh(world,'Oak_tree' if i%3==0 else 'Pine_Tree','riparian_tree_'+str(i),[x,y,h,0,0,i*.67],[scale]*3,trunk=True)
    for i in range(42):
        y=-30+i*1.45
        for side in [0,1]:
            x=(2.1 if side==0 else 23.9)+bank_offset(y)
            for stem in range(3):
                reed=_cylinder(world,f'reed_{i}_{side}_{stem}',[x+.12*stem,y+.12*stem,.62+.08*(i%3)],.012,.54+.12*(i%3),'.25 .32 .12 1',rotation=(.10*stem,.04*i,0),static=True)
                # Decorative reeds bend in nature; rigid stem contacts would
                # create artificial obstacles across an otherwise open bank.
                reed.find('link').remove(reed.find('link/collision'))
                text(reed.find('link/visual'),'visibility_flags',2)
    chosen=_city(world,box)
    # One measured-size roadworks obstacle belongs to the camera/depth task.
    # The other lane remains wide enough to pass with the full vehicle footprint.
    cone=ET.SubElement(world,'model',name='urban_cone');text(cone,'static','true');text(cone,'pose',f'54 .35 {GROUND_Z+.30} 0 0 0');link=ET.SubElement(cone,'link',name='body')
    collision=ET.SubElement(link,'collision',name='cone_collision');cylinder=ET.SubElement(ET.SubElement(collision,'geometry'),'cylinder');text(cylinder,'radius',.22);text(cylinder,'length',.60)
    for label,z0,z1,color in [('orange',-.30,.30,'1 .20 .015 1'),('white_band',-.015,.10,'.94 .94 .87 1')]:
        vertices=[];uv=[];faces=[];segments=40
        for z in [z0,z1]:
            radius=.22*(.30-z)/.60+(.002 if label=='white_band' else 0)
            for i in range(segments):
                angle=i*2*math.pi/segments;vertices.append((radius*math.cos(angle),radius*math.sin(angle),z));uv.append((i/segments,(z+.3)/.6))
        for i in range(segments):
            j=(i+1)%segments;faces.extend([(i,j,i+segments),(j,j+segments,i+segments)])
        dae,_=_mesh_files('urban_cone_'+label,vertices,faces,uv)
        visual=ET.SubElement(link,'visual',name=label);text(ET.SubElement(ET.SubElement(visual,'geometry'),'mesh'),'uri',dae);_material(visual,color)
    base=ET.SubElement(link,'visual',name='rubber_base');text(base,'pose','0 0 -.2875 0 0 0');text(ET.SubElement(ET.SubElement(base,'geometry'),'box'),'size','.48 .48 .025');_material(base,'.07 .08 .075 1')
    manifest={'name':'riverside_reconnaissance','route_description':'muddy suburban undulations, broken-bridge river crossing, opposite muddy bank, connected city street','terrain':{'x_bounds':[-60,110],'y_bounds':[-80,80],'land_height_m':GROUND_Z,'riverbed_height_m':-.55,'west_slope_x':[0,8],'east_slope_x':[18,26],'collision_mesh':str(terrain[1]),'height_function':'terrain_height in tools/mission_scene.py; actual continuous triangulated surface'},'water':{'surface_z':WATER_Z,'bounds':[.9,25.1,-36,36],'deep_channel_x':[8,18],'surface_visual_collision':False,'visual':str(water[0]),'floating_bodies':floating},'city':{'source':'https://github.com/osrf/citysim','commit':'3928b08e2598f5ead2e9b24640fe1bde262a136d','source_license':'Apache-2.0','model_source':'https://fuel.gazebosim.org/1.0/OpenRobotics/models','model_license':'Per-model pinned Fuel metadata; see third_party/mission_assets/manifest.json','scale':CITY_SCALE,'translation_x':CITY_X,'placements':chosen},'mission_waypoints_world':[[-18,0],[-10,.6],[-2,0],[4,0],[8,-2],[14,-2],[21,-1],[27,0],[34,0],[46,0],[58,0],[68,0]],'start_pose':[-18,0,terrain_height(-18,0)+.12,0,0,0],'model_count':len(world.findall('model')),'limits':['Static collision terrain and simplified track contact do not implement deformable mud.','Water visual ripples do not apply a wave load.','Floating logs require the separately implemented floating-body force plugin.']}
    (ROOT/'generated/mission_scene_manifest.json').write_text(json.dumps(manifest,indent=2))
    return manifest
