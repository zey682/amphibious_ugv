import sys,json,hashlib
from pathlib import Path
from datetime import datetime,timezone,timedelta
from playwright.sync_api import sync_playwright
root=Path('/home/zhangenyan/作业/大作业资料/实施记录_履带版/01_环境与选型')
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True)
 ctx=browser.new_context(viewport={'width':1440,'height':1000},locale='en-US',ignore_https_errors=True)
 for i in range(1,len(sys.argv),2):
  name,url=sys.argv[i:i+2];page=ctx.new_page()
  try:
   response=page.goto(url,wait_until='domcontentloaded',timeout=60000)
   page.wait_for_timeout(6000)
   page.screenshot(path=str(root/'截图'/(name+'.png')),full_page=True)
   (root/'来源'/(name+'.html')).write_text(page.content())
   txt=page.locator('body').inner_text()
   (root/'来源'/(name+'.txt')).write_text(txt)
   (root/'来源'/(name+'.json')).write_text(json.dumps({'url':url,'final_url':page.url,'status':response.status if response else None,'time':datetime.now(timezone(timedelta(hours=8))).isoformat(),'screenshot':name+'.png'},ensure_ascii=False,indent=2))
   print(name,page.url,'\n',txt[:18000],flush=True)
   links=page.locator('a[href]').evaluate_all('(as)=>as.map(a=>({text:a.innerText.slice(0,100),url:a.href}))')
   (root/'来源'/(name+'_links.json')).write_text(json.dumps(links,ensure_ascii=False,indent=2))
   print('LINKS',json.dumps([a for a in links if any(s in (a['url']+a['text']).lower() for s in ['btr','argo','amphib','download','license'])][:50]),flush=True)
  except Exception as e: print(name,str(e),flush=True)
  page.close()
 browser.close()
