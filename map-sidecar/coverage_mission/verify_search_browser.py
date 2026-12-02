"""Isolated browser QA for target search; no real flight is started."""
import json
from pathlib import Path
import sys
from urllib.request import Request,build_opener,ProxyHandler
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def main():
    out=ROOT/'coverage_runs/search-smoke';out.mkdir(parents=True,exist_ok=True)
    opener=build_opener(ProxyHandler({}))
    def api(path,data=None):
        req=Request('http://127.0.0.1:8770/api/coverage/'+path,data=json.dumps(data).encode() if data is not None else None,
                    headers={'Content-Type':'application/json'})
        with opener.open(req,timeout=60) as response:return json.load(response)
    if api('state').get('workerActive'):raise RuntimeError('Active task; browser QA must not reconfigure it')
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1800,height=1200),device_scale_factor=2)
        errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto('http://127.0.0.1:8770/',wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#mapTitle').textContent.includes('核心南区')")
        page.locator('#objective').select_option('target_search')
        page.locator('#source').select_option('Scene1')
        page.locator('#taskId').fill('1');page.locator('[data-budget="300"]').click()
        page.locator('#configure').click()
        page.wait_for_function("document.querySelector('#searchTarget').textContent.includes('CENTRAL')")
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('影像 0.1 m')",timeout=45000)
        assert '立面' in page.locator('#searchConclusion').inner_text()
        assert page.locator('#budget').input_value()=='300'
        page.screenshot(path=str(out/'scene1-search.png'),full_page=True)
        page.locator('#map').screenshot(path=str(out/'scene1-search-map.png'))
        # Import a completed synthetic result and ensure future target outcomes are hidden.
        report=json.loads((ROOT/'coverage_runs/search-benchmark/search-benchmark.json').read_text(encoding='utf-8'))
        row=next(r for r in report['rows'] if r['outcome']=='found')
        page.locator('#import').set_input_files(str(ROOT/'coverage_runs/search-benchmark'/row['replay']))
        page.wait_for_function("document.querySelector('#status').textContent==='历史回放'")
        assert '正在寻找' in page.locator('#searchOutcome').inner_text()
        page.locator('#timeline').evaluate("el=>{el.value=el.max;el.dispatchEvent(new Event('input',{bubbles:true}))}")
        assert '发现目标' in page.locator('#searchOutcome').inner_text()
        page.screenshot(path=str(out/'search-found-replay.png'),full_page=True)
        page.locator('#realtime').click();page.wait_for_function("document.querySelector('#status').textContent==='真实底图预览'")
        result=dict(status='passed' if not errors else 'failed',pageErrors=errors,scene='Scene1',nativeMapResolution=.1,
                    targetTask='1',timePreset=300,noFutureDetectionLeak=True,realFlightStarted=False)
        (out/'browser.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(result,ensure_ascii=False));browser.close()
        if errors:raise AssertionError(errors)


if __name__=='__main__':main()
