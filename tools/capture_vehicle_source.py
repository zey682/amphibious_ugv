"""Retain actual Fuel pages, metadata, and thumbnail files for the imported vehicle."""
import hashlib
import json
from datetime import datetime, timezone, timedelta
from pathlib import Path
import requests
import zipfile
from xml.etree import ElementTree as ET
from playwright.sync_api import sync_playwright

workspace=Path(__file__).resolve().parents[1]
out=workspace.parent/'大作业资料/实时记录/01_公开模型与装配'
for part in ['来源','截图']:(out/part).mkdir(parents=True,exist_ok=True)
base='https://fuel.gazebosim.org/1.0/OpenRobotics/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1'
url='https://app.gazebosim.org/OpenRobotics/fuel/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1'
records=[]

def download(name,address):
 response=requests.get(address,timeout=45);response.raise_for_status()
 dest=out/'来源'/name;dest.write_bytes(response.content)
 records.append({'file':str(dest.relative_to(out)),'url':address,'final_url':response.url,'http_status':response.status_code,'content_type':response.headers.get('Content-Type'),'bytes':len(response.content),'sha256':hashlib.sha256(response.content).hexdigest(),'captured_at':datetime.now(timezone(timedelta(hours=8))).isoformat()})
 return response

metadata=download('Fuel实时元数据.json',base).json()
download('Fuel_v10原始下载.zip',base+'/10/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1.zip')
source_root=workspace/'third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1'
source_checks=[]
for source in sorted(source_root.rglob('*')):
 if not source.is_file() or source.name=='source_metadata.json':continue
 relative=source.relative_to(source_root)
 (out/'来源/公开原始模型'/relative).parent.mkdir(parents=True,exist_ok=True)
 response=download(str(Path('公开原始模型')/relative),base+'/10/files/'+relative.as_posix())
 source_checks.append({'file':relative.as_posix(),'original_local_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'fresh_public_sha256':hashlib.sha256(response.content).hexdigest(),'identical':source.read_bytes()==response.content})
(out/'来源/公开模型原件逐文件核对.json').write_text(json.dumps(source_checks,ensure_ascii=False,indent=2))
local_sdf=source_root/'model.sdf';public_sdf=out/'来源/公开原始模型/model.sdf'
canonical_local=ET.canonicalize(local_sdf.read_text(),strip_text=True);canonical_public=ET.canonicalize(public_sdf.read_text(),strip_text=True)
semantic={'comparison':'XML canonicalization with strip_text=True','canonical_sha256_local':hashlib.sha256(canonical_local.encode()).hexdigest(),'canonical_sha256_public':hashlib.sha256(canonical_public.encode()).hexdigest(),'canonical_identical':canonical_local==canonical_public,'byte_identical':local_sdf.read_bytes()==public_sdf.read_bytes()}
(out/'来源/model_sdf语义核对.json').write_text(json.dumps(semantic,ensure_ascii=False,indent=2))
for index in [1,2,3,4,5]:download(f'公开原始缩略图{index}.jpg',base+f'/10/files/thumbnails/{index}.jpg')
download('CC_BY_4_0许可.html','https://creativecommons.org/licenses/by/4.0/')
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,executable_path='/home/zhangenyan/.cache/ms-playwright/chromium-1140/chrome-linux/chrome',args=['--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'])
 context=browser.new_context(viewport={'width':1440,'height':1100},ignore_https_errors=True,locale='en-US')
 def save(page,name,response):
  page.screenshot(path=str(out/'截图'/(name+'.png')),full_page=True)
  (out/'来源'/(name+'.html')).write_text(page.content())
  (out/'来源'/(name+'.txt')).write_text(page.locator('body').inner_text())
  record={'name':name,'url':page.url,'initial_http_status':response.status if response else None,'captured_at':datetime.now(timezone(timedelta(hours=8))).isoformat(),'screenshot_method':'Actual Chromium page pixels, full page; no compositing','note':'Fuel SPA may return HTTP404 for client routes while its public model data and visible app load successfully. File URLs show an already-downloaded original asset and are not a remote webpage screenshot.'}
  (out/'来源'/(name+'.json')).write_text(json.dumps(record,ensure_ascii=False,indent=2));records.append(record)
 page=context.new_page();response=page.goto(url,wait_until='domcontentloaded',timeout=60000);page.wait_for_timeout(12000)
 save(page,'01_Fuel公开车型说明',response)
 for label in ['Model Files']:
  page.get_by_text(label,exact=True).click();page.wait_for_timeout(2000)
 save(page,'02_Fuel模型文件列表',response)
 licensepage=context.new_page();licenseresponse=licensepage.goto('https://creativecommons.org/licenses/by/4.0/',wait_until='domcontentloaded',timeout=60000);licensepage.wait_for_timeout(3000);save(licensepage,'03_CC_BY_4_0许可页面',licenseresponse)
 thumbnail=context.new_page();thumbnail.goto((out/'来源/公开原始缩略图1.jpg').resolve().as_uri(),wait_until='domcontentloaded',timeout=60000);thumbnail.wait_for_timeout(500);save(thumbnail,'04_下载原件浏览器查看',None)
 browser.close()

local=workspace/'third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1'
comparison=[]
for index in [1,2,3,4,5]:
 remote=out/'来源'/f'公开原始缩略图{index}.jpg';saved=local/'thumbnails'/f'{index}.jpg'
 comparison.append({'file':f'thumbnails/{index}.jpg','local_sha256':hashlib.sha256(saved.read_bytes()).hexdigest(),'fresh_remote_sha256':hashlib.sha256(remote.read_bytes()).hexdigest(),'identical':saved.read_bytes()==remote.read_bytes()})
(out/'来源/缩略图原件核对.json').write_text(json.dumps(comparison,ensure_ascii=False,indent=2))
(out/'来源/采集索引.json').write_text(json.dumps({'records':records,'model_identity':{k:metadata[k] for k in ['name','owner','version','private','description','license_name','license_url']},'thumbnail_identity_checks':comparison,'source_file_identity_checks':source_checks},ensure_ascii=False,indent=2))
print(json.dumps({'model':metadata['name'],'version':metadata['version'],'license':metadata['license_name'],'all_thumbnails_match_local':all(row['identical'] for row in comparison),'all_source_files_match_local':all(row['identical'] for row in source_checks),'original_file_count':len(source_checks),'output':str(out)},ensure_ascii=False,indent=2))
