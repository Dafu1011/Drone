"""Read-only UI verification of the actual CLI feed and all Scene map extents."""
import json
import argparse
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',default=str(ROOT/'coverage_runs/console-link-check'))
    args=parser.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1800,height=1200),device_scale_factor=2)
        errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto('http://127.0.0.1:8770/?follow=cli',wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#mode').textContent.includes('命令行')")
        before=page.request.get('http://127.0.0.1:8770/api/coverage/state').json()
        assert before['external'] and before['metrics']['elapsed']>0
        assert not page.locator('#coverage').inner_text().startswith('0.0')
        page.locator('#mapRegion').select_option('overview')
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 1 m')",timeout=45000)
        page.wait_for_timeout(3000)
        page.locator('#map').screenshot(path=str(out/'all-scenes-overview.png'))
        page.locator('#mapRegion').select_option('task')
        # Larger Scenes legitimately use overview/display tiles at fit-to-ROI.
        # Zoom to inspect native imagery rather than assuming every ROI fits at 0.1 m.
        page.wait_for_timeout(1500)
        page.locator('#map').screenshot(path=str(out/'task-extent.png'))
        for _ in range(4):
            if '影像 0.1 m' in page.locator('#mapBadge').inner_text():break
            page.locator('#zoomIn').click();page.wait_for_timeout(1000)
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 0.1 m')",timeout=45000)
        page.wait_for_timeout(1500);page.locator('#map').screenshot(path=str(out/'actual-cli-coverage.png'))
        page.screenshot(path=str(out/'actual-cli-console.png'),full_page=True)
        page.locator('#mapRegion').select_option('Scene6')
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 0.1 m')",timeout=45000)
        page.wait_for_timeout(2000);page.locator('#map').screenshot(path=str(out/'scene6-north.png'))
        after=page.request.get('http://127.0.0.1:8770/api/coverage/state').json()
        assert after['id']==before['id'] and after['search']['task']['region']==before['search']['task']['region']
        metadata=page.request.get('http://127.0.0.1:8770/api/coverage/district-map').json()
        assert {r['id'] for r in metadata['regions']}=={'District01','Scene1','Scene2','Scene3','Scene4','Scene5','Scene6'}
        page.locator('#mapRegion').select_option('task')
        if not after['workerActive']:
            page.locator('#liveReplay').click();page.wait_for_function("document.querySelector('#status').textContent==='历史回放'")
            page.locator('#timeline').evaluate("el=>{el.value=0;el.dispatchEvent(new Event('input',{bubbles:true}))}")
            assert page.locator('#coverage').inner_text().startswith('0.0')
            if after.get('search'):
                assert page.locator('#searchOutcome').inner_text()=='正在寻找目标'
                assert not page.locator('#liveCamera').is_visible()
            page.locator('#timeline').evaluate("el=>{el.value=el.max;el.dispatchEvent(new Event('input',{bubbles:true}))}")
            assert not page.locator('#coverage').inner_text().startswith('0.0')
            if after.get('search',{}).get('outcome')=='found':
                assert page.locator('#searchOutcome').inner_text()=='发现目标 · 多帧确认'
        report=dict(status='passed' if not errors else 'failed',mission=before['id'],elapsed=before['metrics']['elapsed'],
                    coverage=before['metrics']['coverage'],regionOutlines=[r['id'] for r in metadata['regions']],
                    region=before['search']['task']['region'],task=before['search']['task']['id'],searchOutcome=before['search']['outcome'],
                    viewChangeDidNotChangeTask=True,cliSynced=True,pageErrors=errors)
        (out/'browser.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(report,ensure_ascii=False));browser.close()
        if errors:raise AssertionError(errors)


if __name__=='__main__':main()
