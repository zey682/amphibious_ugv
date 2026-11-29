"""Save genuine public model pages and search results with HTTP and time metadata."""
import sys,json
from pathlib import Path
from datetime import datetime,timezone,timedelta
from playwright.sync_api import sync_playwright
root=Path(__file__).resolve().parents[1].parent/'大作业资料/实时记录/02_场景搜集'
for part in ['截图','来源']:(root/part).mkdir(parents=True,exist_ok=True)
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True)
 ctx=browser.new_context(viewport={'width':1440,'height':1050},locale='en-US',ignore_https_errors=True)
 for i in range(1,len(sys.argv),2):
  name,url=sys.argv[i:i+2];page=ctx.new_page()
  try:
   response=page.goto(url,wait_until='domcontentloaded',timeout=60000);page.wait_for_timeout(3500)
   page.screenshot(path=str(root/'截图'/(name+'.png')),full_page=True)
   (root/'来源'/(name+'.html')).write_text(page.content());(root/'来源'/(name+'.txt')).write_text(page.locator('body').inner_text())
   (root/'来源'/(name+'.json')).write_text(json.dumps({'url':url,'final_url':page.url,'http_status':response.status if response else None,'capture_time':datetime.now(timezone(timedelta(hours=8))).isoformat(),'method':'Chromium full-page screenshot'},ensure_ascii=False,indent=2));print(name,page.url,flush=True)
  except Exception as e:print(name,type(e).__name__,str(e),flush=True)
  page.close()
 browser.close()
