"""Inspect the actual Scene preview in an isolated headless browser; no flight."""
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def main():
    output = ROOT/'coverage_runs/prediction-implementation'
    output.mkdir(parents=True, exist_ok=True)
    errors, requests = [], []
    with sync_playwright() as runtime:
        browser = runtime.chromium.launch(
            executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',
            headless=True)
        page = browser.new_page(viewport=dict(width=1580, height=1080), device_scale_factor=1)
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.on('request', lambda request: requests.append(request.url))
        page.goto('http://127.0.0.1:8771/', wait_until='domcontentloaded')
        page.wait_for_function("document.querySelectorAll('#comparisonRows tr').length===3 && !document.querySelector('#build').disabled", timeout=180000)
        page.wait_for_function("document.querySelector('#potentialMetric').textContent.indexOf('—')<0", timeout=15000)
        # Select the 30 m layer, compare all base maps, and inspect camera orientation.
        page.locator('[data-height="30"]').click()
        shots = []
        for mode in ['ground', 'obstacle', 'flyable', 'opportunity', 'currentView', 'route']:
            page.locator('[data-mode="'+mode+'"]').click()
            page.wait_for_timeout(250)
            name = 'Scene1-'+mode+'.png'
            page.locator('#mapStage').screenshot(path=str(output/name))
            shots.append(name)
        page.locator('#yaw').fill('90')
        page.locator('#yaw').dispatch_event('input')
        page.wait_for_timeout(1000)
        assert not page.locator('#toast').is_visible(), page.locator('#toast').inner_text()
        page.locator('[data-mode="route"]').click()
        timeline = page.locator('#timeline')
        end = timeline.get_attribute('max')
        timeline.fill('0')
        timeline.dispatch_event('input')
        first = page.locator('#scrubCoverage').inner_text()
        timeline.evaluate("el => {el.value=el.max; el.dispatchEvent(new Event('input', {bubbles:true}));}")
        last = page.locator('#scrubCoverage').inner_text()
        assert float(first.split()[1].rstrip('%')) <= float(last.split()[1].rstrip('%'))
        page.wait_for_timeout(200)
        page.screenshot(path=str(output/'Scene1-preview.png'), full_page=True)
        page.locator('[data-height="50"]').click()
        assert '50' in page.locator('#heightBadge').inner_text()
        page.locator('[data-height="20"]').click()
        assert '20' in page.locator('#heightBadge').inner_text()
        page.locator('[data-height="30"]').click()
        # Responsive page remains readable and has no horizontal page overflow.
        page.set_viewport_size(dict(width=900, height=1000))
        page.wait_for_timeout(300)
        overflow = page.evaluate('document.documentElement.scrollWidth > innerWidth + 1')
        assert not overflow, 'Responsive page overflows horizontally'
        page.screenshot(path=str(output/'Scene1-preview-narrow.png'), full_page=True)
        assert not errors, errors
        assert not any('/api/coverage/' in url for url in requests), 'Preview called mission control API'
        report = dict(status='passed', scene='Scene1', maps=shots, pageErrors=errors,
                      viewRequestCount=sum('/api/prediction/view' in url for url in requests),
                      firstReplayCoverage=first, finalReplayCoverage=last,
                      comparison=page.locator('#comparisonRows').inner_text(),
                      responsiveNoOverflow=True, flightControlRequests=0)
        (output/'browser-report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
        print(json.dumps(report, ensure_ascii=False))
        browser.close()


if __name__ == '__main__':
    main()
