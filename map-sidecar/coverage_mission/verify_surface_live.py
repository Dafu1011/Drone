"""Read-only browser verification of a completed version-2 search flight."""
import json,sys
from pathlib import Path
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright

def main():
    folder=ROOT/'coverage_runs/three-dimensional-acceptance/live-browser';folder.mkdir(exist_ok=True)
    errors=[]
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1600,height=1100),device_scale_factor=1)
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto('http://127.0.0.1:8770/?follow=cli',wait_until='domcontentloaded')
        page.wait_for_function("!document.querySelector('#surfacePanel').hidden",timeout=60000)
        data=page.request.get('http://127.0.0.1:8770/api/coverage/world').json()
        assert not data['workerActive'];assert data['surfaceCoverage']['version']==2
        expected=f"{data['metrics']['surfaceVoxels']:,}"
        assert expected in page.locator('#coverage').inner_text()
        page.locator('#surfaceMap').scroll_into_view_if_needed();page.wait_for_timeout(500)
        screenshot=folder/'flight-3d.png';page.locator('#surfaceMap').screenshot(path=str(screenshot))
        pixels=np.asarray(Image.open(screenshot).convert('RGB'),dtype=float)
        green=int(((pixels[:,:,1]>pixels[:,:,0]+30)&(pixels[:,:,1]>pixels[:,:,2]+15)).sum())
        blue=int(((pixels[:,:,2]>pixels[:,:,0]+30)&(pixels[:,:,2]>pixels[:,:,1]+25)).sum())
        assert green>100 and blue>20,(green,blue)
        page.locator('#showScanned').uncheck();page.wait_for_timeout(100)
        hidden=folder/'flight-known-hidden.png';page.locator('#surfaceMap').screenshot(path=str(hidden))
        h=np.asarray(Image.open(hidden).convert('RGB'),dtype=float)
        hidden_green=int(((h[:,:,1]>h[:,:,0]+30)&(h[:,:,1]>h[:,:,2]+15)).sum())
        assert hidden_green<green*.1,(green,hidden_green)
        page.locator('#showScanned').check();page.wait_for_timeout(100)
        page.screenshot(path=str(folder/'flight-console.png'),full_page=True)
        page.locator('#liveReplay').click();page.wait_for_function("document.querySelector('#timeLabel').textContent.includes('回放')")
        slider=page.locator('#timeline');slider.fill('0');slider.dispatch_event('input');page.wait_for_timeout(150)
        assert page.locator('#coverage').inner_text().strip()=='0 格'
        slider.fill(str(data['metrics']['elapsed']));slider.dispatch_event('input');page.wait_for_function("t=>document.querySelector('#coverage').textContent.includes(t)",arg=expected)
        legacy=browser.new_page(viewport=dict(width=1600,height=1100));legacy.on('pageerror',lambda e:errors.append(str(e)))
        legacy.goto('http://127.0.0.1:8765',wait_until='domcontentloaded')
        legacy.wait_for_function("document.querySelector('#searchCoverageStatus').textContent.includes('三维参考表面')",timeout=30000)
        linked=legacy.request.get('http://127.0.0.1:8765/api/search-coverage').json()
        assert linked['id']==data['id'] and linked['surfaceCoverage']==data['surfaceCoverage']
        assert linked['states']==data['states'] and linked['trail']==data['trail']
        legacy.locator('#focusSearchCoverage').click();legacy.wait_for_timeout(400)
        legacy.locator('#coverage').screenshot(path=str(folder/'flight-top-summary.png'))
        assert not errors,errors;browser.close()
    report=dict(status='passed',id=data['id'],greenPixels=green,routePixels=blue,replayStartsEmpty=True,
                same3dEvidenceOnBothMaps=True,knownLayerToggle=True,pageErrors=errors,surfaceVoxels=data['metrics']['surfaceVoxels'])
    (folder/'report.json').write_text(json.dumps(report,indent=2),encoding='utf8');print(json.dumps(report))

if __name__=='__main__':main()
