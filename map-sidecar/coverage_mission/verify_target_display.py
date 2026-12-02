"""Read-only verification of dataset markers, task switching and historical evidence."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'coverage_runs/test-runtime'))
from playwright.sync_api import sync_playwright


def magenta(path):
    pixels = np.asarray(Image.open(path).convert('RGB'), dtype=float)
    return int(((pixels[:, :, 0] > pixels[:, :, 1] + 40) &
                (pixels[:, :, 2] > pixels[:, :, 1] + 40)).sum())


def main():
    output = ROOT / 'coverage_runs/target-annotation-acceptance'
    output.mkdir(exist_ok=True)
    errors = []
    with sync_playwright() as runtime:
        browser = runtime.chromium.launch(
            executable_path=r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe', headless=True)
        page = browser.new_page(viewport=dict(width=1600, height=1100), device_scale_factor=1)
        page.on('pageerror', lambda e: errors.append(str(e)))
        base = 'http://127.0.0.1:8770'
        before = page.request.get(base + '/api/coverage/world').json()
        assert not before['workerActive'] and before['search']['task']['id'] == '99'
        record = ROOT / 'coverage_runs/search' / (before['id'] + '.json')
        original_hash = hashlib.sha256(record.read_bytes()).hexdigest()
        page.goto(base + '/?follow=cli', wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#targetAnnotationControls').dataset.task==='99'", timeout=60000)
        assert page.locator('#showDatasetTarget').is_checked()
        diagnostic = page.locator('#datasetTargetDiagnostic').inner_text()
        assert '17 个实测' in diagnostic and '72.2 m' in diagnostic, diagnostic
        coordinates = page.locator('#datasetTargetCoordinates').inner_text()
        assert '-5336.10' in coordinates and '6713.20' in coordinates and '0.05' in coordinates
        page.locator('#datasetTargetReferenceBox summary').click()
        page.wait_for_function("document.querySelector('#datasetTargetReference').naturalWidth>0")
        page.locator('#targetAnnotationControls').screenshot(path=str(output / 'target-controls.png'))
        page.locator('#locateDatasetTarget').click()
        page.wait_for_function("!document.querySelector('#surfaceTargetLabel').hidden")
        assert page.locator('#surfaceTargetLabel').inner_text() == '数据集目标 #99'
        page.wait_for_timeout(800)
        page.locator('#surfaceMap').locator('..').screenshot(path=str(output / 'task99-3d-target.png'))
        page.locator('#map').screenshot(path=str(output / 'task99-map-target.png'))
        visible = magenta(output / 'task99-map-target.png')
        assert visible > 100, visible
        page.locator('#showDatasetTarget').uncheck()
        page.wait_for_function("document.querySelector('#surfaceTargetLabel').hidden")
        page.locator('#map').screenshot(path=str(output / 'task99-target-hidden.png'))
        hidden = magenta(output / 'task99-target-hidden.png')
        assert visible - hidden > 100, (visible, hidden)
        page.reload(wait_until='domcontentloaded')
        page.wait_for_function("document.querySelector('#datasetTargetStatus').textContent==='任务目标标注已隐藏'")
        assert not page.locator('#showDatasetTarget').is_checked()
        page.locator('#showDatasetTarget').check()
        page.wait_for_function("document.querySelector('#targetAnnotationControls').dataset.task==='99'")
        page.locator('#import').set_input_files(str(record))
        page.wait_for_function("document.querySelector('#timeLabel').textContent==='回放 0.0 s'")
        empty = page.locator('#datasetTargetDiagnostic').inner_text()
        assert '0 个实测' in empty and '最近水平距离' not in empty, empty
        assert page.locator('#surfaceTargetLabel').inner_text() == '数据集目标 #99'
        timeline = page.locator('#timeline')
        timeline.fill(str(before['metrics']['elapsed']))
        timeline.dispatch_event('input')
        page.wait_for_function("document.querySelector('#datasetTargetDiagnostic').textContent.includes('17 个实测')")
        assert '72.2 m' in page.locator('#datasetTargetDiagnostic').inner_text()

        other_file = ROOT / 'coverage_runs/search/20261108-165755-b98c0d64.json'
        other = json.loads(other_file.read_text(encoding='utf8'))['search']['task']
        assert other['id'] != '99'
        page.locator('#import').set_input_files(str(other_file))
        page.wait_for_function("id=>document.querySelector('#targetAnnotationControls').dataset.task===id", arg=other['id'])
        assert other['region'] in page.locator('#datasetTargetStatus').inner_text()
        other_annotation = page.request.get(base + '/api/coverage/target-annotation', params={
            'task': other['id'], 'region': other['region']}).json()
        assert f"{other_annotation['pointENU'][0]:.2f}" in page.locator('#datasetTargetCoordinates').inner_text()
        page.locator('#import').set_input_files(str(record))
        page.wait_for_function("document.querySelector('#targetAnnotationControls').dataset.task==='99'")
        timeline.fill(str(before['metrics']['elapsed']))
        timeline.dispatch_event('input')
        page.wait_for_function("document.querySelector('#datasetTargetDiagnostic').textContent.includes('17 个实测')")
        page.locator('#locateDatasetTarget').click()
        page.screenshot(path=str(output / 'task99-page.png'), full_page=True)

        # Check one dataset annotation in every Scene against both map servers.
        rows = json.loads((ROOT.parent / 'CityAVOS/data/target_information_605.json').read_text(encoding='utf-8-sig'))
        scenes = []
        for scene in range(1, 7):
            row = next(r for r in rows if str(r['scene_id']) == str(scene))
            query = {'task': str(row['mission_id']), 'region': 'Scene' + str(scene)}
            a = page.request.get(base + '/api/coverage/target-annotation', params=query).json()
            b = page.request.get('http://127.0.0.1:8765/api/search-target', params=query).json()
            expected = [row['target_pos'][1], row['target_pos'][0], -row['target_pos'][2]]
            assert a == b and a['pointENU'] == expected and a['displayOnly']
            image = page.request.get(base + '/api/coverage/target-reference', params=query)
            assert image.ok and image.headers['content-type'].startswith('image/')
            scenes.append(query)

        original = browser.new_page(viewport=dict(width=1600, height=1100))
        original.on('pageerror', lambda e: errors.append(str(e)))
        original.goto('http://127.0.0.1:8765', wait_until='domcontentloaded')
        original.wait_for_function("document.querySelector('#datasetTargetStatus').textContent.includes('任务 99')", timeout=60000)
        assert '17 个实测' in original.locator('#datasetTargetDiagnostic').inner_text()
        original.locator('#locateDatasetTarget').click()
        original.wait_for_timeout(700)
        original.locator('#coverage').screenshot(path=str(output / 'task99-original-map.png'))
        assert magenta(output / 'task99-original-map.png') > 100
        after = page.request.get(base + '/api/coverage/world').json()
        for key in ('id', 'search', 'world', 'metrics', 'trail', 'surfaceCoverage'):
            assert before[key] == after[key], key
        assert original_hash == hashlib.sha256(record.read_bytes()).hexdigest()
        assert not errors, errors
        browser.close()
    report = dict(status='passed', id=before['id'], diagnostic=diagnostic, coordinates=coordinates,
                  defaultVisible=True, twoAndThreeDimensional=True, togglePersists=True,
                  replayEvidenceTimeFiltered=True, switchedTask=other, bothMapServers=True,
                  allSixScenes=scenes, pageErrors=errors, missionAndRecordUnchanged=True,
                  recordSha256=original_hash, markerPixelDifference=visible - hidden)
    (output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf8')
    print(json.dumps(report, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
