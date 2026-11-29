"""Capture Fuel model searches through the site's visible search control."""
import json
from datetime import datetime, timezone
from pathlib import Path

from playwright.sync_api import sync_playwright

evidence = Path(__file__).resolve().parents[2] / '大作业资料/实时记录/01_场景来源'
with sync_playwright() as playwright:
    browser = playwright.chromium.launch(headless=True)
    context = browser.new_context(viewport={'width': 1440, 'height': 1050}, ignore_https_errors=True)
    for term, name in [('city', '18_Fuel城市检索界面'), ('terrain', '19_Fuel地形检索界面')]:
        page = context.new_page()
        response = page.goto('https://app.gazebosim.org/fuel/models', wait_until='domcontentloaded', timeout=45000)
        page.wait_for_timeout(3500)
        search = page.locator('input[type=search]')
        search.fill(term)
        search.press('Enter')
        page.wait_for_timeout(4000)
        page.screenshot(path=str(evidence / '截图' / (name + '.png')))
        (evidence / '来源' / (name + '.html')).write_text(page.content())
        (evidence / '来源' / (name + '.txt')).write_text(page.locator('body').inner_text())
        (evidence / '来源' / (name + '.json')).write_text(json.dumps({
            'url': page.url, 'initial_http_status': response.status if response else None,
            'capture_time': datetime.now(timezone.utc).isoformat(), 'search_text': term,
            'method': 'Chromium search input fill and Enter, viewport screenshot',
            'note': 'Fuel SPA routes may return HTTP404 while the client application renders the model list.'
        }, ensure_ascii=False, indent=2))
        print(name, page.url, page.locator('body').inner_text()[-250:], flush=True)
        page.close()
    browser.close()
