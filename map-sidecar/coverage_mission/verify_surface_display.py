"""Render independent 3D camera checks without replacing the user's CLI feed."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright

def main():
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);args=p.parse_args()
    folder=args.folder.resolve();output=folder/'browser';output.mkdir(exist_ok=True)
    errors=[];rows=[]
    with sync_playwright() as runtime:
        browser=runtime.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1500,height=1050),device_scale_factor=1)
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto('http://127.0.0.1:8770/?follow=cli',wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#coverageCaption').textContent.length>5")
        for scene in ['Scene1','Scene2','Scene3','Scene4','Scene5','Scene6']:
            data=json.loads((folder/(scene+'.json')).read_text(encoding='utf8'))
            page.locator('#import').set_input_files(str(folder/(scene+'.json')))
            page.wait_for_function("document.querySelector('#timeLabel').textContent==='回放 0.0 s' && !document.querySelector('#surfacePanel').hidden",timeout=60000)
            assert page.locator('#coverage').inner_text().strip()=='0 格'
            timeline=page.locator('#timeline');timeline.fill(str(data['metrics']['elapsed']));timeline.dispatch_event('input')
            expected=f"{data['metrics']['surfaceVoxels']:,}"
            page.wait_for_function("text=>document.querySelector('#coverage').textContent.includes(text)",arg=expected,timeout=60000)
            page.locator('#surfaceMap').scroll_into_view_if_needed();page.wait_for_timeout(600)
            assert page.evaluate("!!document.querySelector('#surfaceMap').getContext('webgl')")
            shot=output/(scene+'-3d.png');page.locator('#surfaceMap').screenshot(path=str(shot))
            pixels=np.asarray(Image.open(shot).convert('RGB'),dtype=float)
            green=(pixels[:,:,1]>pixels[:,:,0]+30)&(pixels[:,:,1]>pixels[:,:,2]+15)
            assert green.sum()>100, (scene,'missing real green 3D evidence')
            # A height filter changes pixels rather than just changing a label.
            page.locator('#surfaceHigh').fill('3');page.locator('#surfaceHigh').dispatch_event('change');page.wait_for_timeout(200)
            lower=output/(scene+'-lower.png');page.locator('#surfaceMap').screenshot(path=str(lower))
            change=int(np.any(np.asarray(Image.open(lower).convert('RGB'))!=pixels,axis=2).sum())
            assert change>100,(scene,'height filter has no effect')
            page.locator('#surfaceReset').click();rows.append(dict(scene=scene,greenPixels=int(green.sum()),heightFilterChangedPixels=change,replayStartsEmpty=True))
            print(scene,'3D rendering and height-aware replay passed',flush=True)
        assert not errors,errors
        browser.close()
    (output/'report.json').write_text(json.dumps(dict(status='passed',scenes=rows,pageErrors=errors,searchFeedReplaced=False),ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':main()
