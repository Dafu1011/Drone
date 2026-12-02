"""Exercise the local application in an isolated, headless Edge context."""
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def main():
    out=ROOT/'coverage_runs/district01-live';out.mkdir(parents=True,exist_ok=True)
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1800,height=1200),device_scale_factor=2)
        errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto('http://127.0.0.1:8770/?replay=latest',wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#status').textContent==='历史回放'")
        page.locator('#fit').click()
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 1 m')",timeout=45000)
        page.screenshot(path=str(out/'district-overview.png'),full_page=True)
        page.locator('#locate').click()
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 0.1 m')",timeout=30000)
        page.screenshot(path=str(out/'district-flight.png'),full_page=True)
        page.locator('#map').screenshot(path=str(out/'district-flight-map.png'))
        page.locator('[data-layer=semantic]').click();page.wait_for_timeout(1500)
        page.locator('#map').screenshot(path=str(out/'district-mask-map.png'))
        page.locator('[data-layer=coverage]').click()
        page.locator('#map').click(position=dict(x=450,y=250));page.wait_for_timeout(500)
        if not page.locator('#inspection').inner_text().startswith('E '):raise AssertionError('Fine cell inspection failed')
        final_coverage=page.locator('#coverage').inner_text()
        page.locator('#timeline').evaluate("el=>{el.value=0;el.dispatchEvent(new Event('input',{bubbles:true}))}")
        if not page.locator('#coverage').inner_text().startswith('0.0000'):raise AssertionError('Replay leaked future coverage')
        page.locator('#timeline').evaluate("el=>{el.value=el.max;el.dispatchEvent(new Event('input',{bubbles:true}))}")
        if page.locator('#coverage').inner_text()!=final_coverage:raise AssertionError('Replay did not restore measured coverage')
        report=dict(status='passed' if not errors else 'failed',pageErrors=errors,replayNoFutureLeak=True,mapBadge=page.locator('#mapBadge').inner_text(),
            inspection=page.locator('#inspection').inner_text(),coverage=page.locator('#coverage').inner_text(),screenshots=['district-overview.png','district-flight.png','district-flight-map.png','district-mask-map.png'])
        (out/'browser-check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(report,ensure_ascii=False));browser.close()
        if errors:raise AssertionError(errors)


if __name__=='__main__':main()
