"""Read-only verification: both maps render the same completed CLI search mask."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'coverage_runs/result-display-check')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    errors=[];network_errors=[]
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',headless=True)
        page=browser.new_page(viewport=dict(width=1600,height=1100),device_scale_factor=1.5)
        page.on('pageerror',lambda error:errors.append(str(error)))
        page.on('requestfailed',lambda request:network_errors.append(dict(url=request.url,error=request.failure))
                if '/api/coverage/' in request.url and request.failure!='net::ERR_ABORTED' else None)
        page.goto('http://127.0.0.1:8770/?follow=cli',wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#mode').textContent.includes('命令行')")
        data=page.request.get('http://127.0.0.1:8770/api/coverage/world').json()
        assert not data['workerActive'], 'Do not inspect replay during an active mission'
        assert page.locator('#mapRegion').input_value()=='activity'
        # A large activity extent intentionally uses overview tiles. Native
        # 0.1 m zoom levels are checked separately for every Scene.
        page.wait_for_function("document.querySelector('#mapBadge').textContent.includes('已绘制影像') && !document.querySelector('#mapBadge').textContent.includes('加载中')",timeout=45000)
        page.wait_for_timeout(1800)
        page.wait_for_function("document.querySelector('#toast').hidden",timeout=15000)
        assert '未确认目标' in page.locator('#searchConclusion').inner_text() if data['search']['outcome']=='inconclusive' else True
        assert data['search']['reason'] in page.locator('#searchReason').inner_text()
        scanned=data['states'].count(2)
        assert scanned>0 and scanned*data['world']['resolution']**2==data['metrics']['coveredArea']
        assert f"{round(data['metrics']['coveredArea']):,}" in page.locator('#coverageCaption').inner_text()
        # Verify actual pixels at known scanned cell centres, not just an area label.
        pixels=page.evaluate("""async data=>{
          const {activityBounds,scannedGrid}=await import('/coverage-display.mjs');
          const canvas=document.querySelector('#map'),ctx=canvas.getContext('2d'),b=activityBounds(data.world,data);
          const W=canvas.clientWidth,H=canvas.clientHeight,s=Math.min((W-60)/(b[2]-b[0]),(H-60)/(b[3]-b[1]));
          const ox=(W-(b[2]-b[0])*s)/2,oy=(H-(b[3]-b[1])*s)/2,g=scannedGrid(data.world,data),dpr=canvas.width/W;
          window.coverageSamplePixels=g.ids.filter((_,i)=>i%Math.max(1,Math.floor(g.ids.length/10000))===0).map(i=>{const x=g.bounds[0]+(i%g.width+.5)*g.resolution,y=g.bounds[1]+(Math.floor(i/g.width)+.5)*g.resolution;return [Math.round((ox+(x-b[0])*s)*dpr),Math.round((oy+(b[3]-y)*s)*dpr)];});
          return window.coverageSamplePixels.map(([x,y])=>[...ctx.getImageData(x,y,1,1).data]);
        }""",data)
        page.locator('#map').screenshot(path=str(args.output/'search-map-scanned.png'))
        page.screenshot(path=str(args.output/'search-console-result.png'),full_page=True)
        page.locator('#showScanned').uncheck();page.wait_for_timeout(150)
        hidden=page.evaluate("coverageSamplePixels.map(([x,y])=>[...document.querySelector('#map').getContext('2d').getImageData(x,y,1,1).data])")
        changed=sum(a!=b for a,b in zip(pixels,hidden));assert changed>len(pixels)*.75,(changed,len(pixels))
        page.locator('#showScanned').check()
        # Replay must start with no observed cells and retain the final observations.
        page.locator('#liveReplay').click();page.wait_for_function("document.querySelector('#status').textContent==='历史回放'")
        page.locator('#timeline').evaluate("e=>{e.value=0;e.dispatchEvent(new Event('input',{bubbles:true}));}")
        assert float(page.locator('#coverage').inner_text().replace('%','').strip())==0
        assert page.locator('#searchOutcome').inner_text()=='正在寻找目标'
        page.locator('#timeline').evaluate("e=>{e.value=e.max;e.dispatchEvent(new Event('input',{bubbles:true}));}")
        assert f"{round(data['metrics']['coveredArea']):,}" in page.locator('#coverageCaption').inner_text()
        legacy=browser.new_page(viewport=dict(width=1600,height=1100),device_scale_factor=1.5)
        legacy.on('pageerror',lambda error:errors.append(str(error)))
        legacy.goto('http://127.0.0.1:8765',wait_until='domcontentloaded')
        legacy.wait_for_function("document.querySelector('#searchCoverageStatus').textContent.includes('已扫')",timeout=20000)
        linked=legacy.request.get('http://127.0.0.1:8765/api/search-coverage').json()
        assert linked['id']==data['id'] and linked['states']==data['states'] and linked['trail']==data['trail']
        exported=legacy.request.get('http://127.0.0.1:8765/api/search-export').json()
        assert exported['id']==data['id'] and exported['states']==data['states']
        legacy.locator('#focusSearchCoverage').click()
        legacy.locator('#coverage').locator('..').locator('.expand-map').click()
        legacy.wait_for_timeout(3500)
        legacy.locator('#coverage').screenshot(path=str(args.output/'original-map-scanned.png'))
        legacy.screenshot(path=str(args.output/'original-map-console.png'),full_page=True)
        assert f"{round(data['metrics']['coveredArea']):,}" in legacy.locator('#searchCoverageStatus').inner_text()
        assert not errors,errors
        assert not network_errors,network_errors
        report=dict(status='passed',mission=data['id'],scannedCells=scanned,coveredArea=data['metrics']['coveredArea'],
                    testedScannedPixels=len(pixels),changedScannedPixels=changed,defaultView='activity',
                    sameMaskOnBothMaps=True,sameTrailOnBothMaps=True,replayStartsEmpty=True,outcome=data['search']['outcome'],pageErrors=errors,networkErrors=network_errors)
        (args.output/'browser.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(report,ensure_ascii=False));browser.close()


if __name__=='__main__':main()
