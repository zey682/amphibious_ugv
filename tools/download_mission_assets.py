"""Download versioned public urban assets, keeping source metadata and file hashes."""
from pathlib import Path
import requests,json,concurrent.futures,urllib.parse,hashlib,time
root=Path(__file__).resolve().parents[1];out=root/'third_party/mission_assets';ev=root.parent/'大作业资料/实时记录/02_场景搜集/来源';base='https://fuel.gazebosim.org/1.0/OpenRobotics/models/'
names=['law_office','salon','thrift_shop','post_office','house_1','house_2','house_3','fast_food','grocery_store','police_station','lamp_post','stop_sign','construction_cone','hatchback','pickup','fire_hydrant','postbox','truss_bridge']
def obtain(name):
 url=base+urllib.parse.quote(name.replace('_',' '));r=requests.get(url,timeout=20);r.raise_for_status();meta=r.json();folder=out/name;folder.mkdir(exist_ok=True,parents=True);(folder/'source_metadata.json').write_text(json.dumps(meta,indent=2));v=meta['version'];tree=requests.get(url+'/'+str(v)+'/files',timeout=25).json();(folder/'source_file_tree.json').write_text(json.dumps(tree,indent=2));files=[]
 def walk(items):
  for x in items:
   if x.get('children'):walk(x['children'])
   elif not x.get('children') and '.' in x['name'] and not '/thumbnails/' in x['path']:
    files.append({'name':name,'url':url+'/'+str(v)+'/files'+x['path'],'path':x['path'].lstrip('/')})
 walk(tree['file_tree']);return {'directory':name,'metadata':meta,'files':files,'url':url}
assets=[]
with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
 for fut in concurrent.futures.as_completed([pool.submit(obtain,n) for n in names]):
  try:a=fut.result();assets.append(a);print('metadata',a['directory'],a['metadata']['name'],len(a['files']),flush=True)
  except Exception as e:print('metadatafail',str(e),flush=True)
files=[f for a in assets for f in a['files']]
def download(item):
 target=out/item['name']/item['path'];target.parent.mkdir(parents=True,exist_ok=True)
 for i in range(3):
  try:
   r=requests.get(item['url'],timeout=25);r.raise_for_status();target.write_bytes(r.content);item['bytes']=len(r.content);item['sha256']=hashlib.sha256(r.content).hexdigest();return item
  except Exception as e:
   if i==2:item['failure']=str(e);return item
with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
 for item in pool.map(download,files):print('file',item['name'],item['path'],item.get('bytes',item.get('failure')),flush=True)
manifest={'assets':assets,'source_city_layout':{'url':'https://github.com/osrf/citysim','commit':'3928b08e2598f5ead2e9b24640fe1bde262a136d','license':'Apache-2.0'},'note':'Per-model Fuel license and exact version are recorded; all downloaded source files are unmodified.'}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2));(ev/'mission_asset_manifest.json').write_text(json.dumps(manifest,indent=2));print('DONE',len(assets),len(files),flush=True)
