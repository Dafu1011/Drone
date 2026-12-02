"""Build missing Scene previews offline; never imports or controls AirSim."""
import argparse
import json
from pathlib import Path
import time

from .prediction_server import PredictionManager, atomic_json

ROOT = Path(__file__).resolve().parents[1]
SCENES = tuple('Scene'+str(i) for i in range(1, 7))


def budget_argument(value):
    return None if value.lower() == 'unlimited' else float(value)


def prepare(root=ROOT, scenes=SCENES, budget=1800., force=False):
    manager = PredictionManager(root)
    results = []
    destination = Path(root)/'coverage_runs'/'scene-maps'/'preassessment-build.json'
    for scene in scenes:
        started = time.monotonic()
        previous = manager.latest(scene)
        reuse = (not force and previous.get('status') == 'complete' and
                 [layer['height'] for layer in previous['result']['layers']] == [20., 30., 50.])
        if reuse:
            job = previous
            print(scene+': compatible three-height preview retained '+job['id'], flush=True)
        else:
            submitted = manager.build(dict(scene=scene, heights=[20,30,50], budget=budget,
                cellSize=2, spacing=20, hfov=120, maxRange=200, speed=5, clearance=3))
            last = None
            while True:
                job = manager.job(submitted['id'])
                progress = job.get('progress', {}).get('message')
                if progress != last:
                    print(scene+': '+str(progress), flush=True)
                    last = progress
                if job['status'] != 'running':
                    # The worker publishes status immediately before atomic
                    # persistence. Join before accepting files as complete.
                    manager.worker.join()
                    break
                manager.worker.join(timeout=2.)
            if job['status'] != 'complete':
                raise RuntimeError(scene+': '+str(job.get('error')))
        result = job['result']
        assert len(result['layers']) == 3 and result['actualObservedArea'] == 0
        record = dict(scene=scene, id=job['id'], reused=reuse, status=job['status'],
            seconds=round(time.monotonic()-started, 2), options=result['options'],
            world=result['world'], targetArea=result['targetArea'],
            knownTargetArea=result['knownTargetArea'], effectiveCellSize=result['effectiveCellSize'],
            layers=[dict(height=layer['height'], safeArea=layer['safeArea'],
                candidates=layer['candidateCount'], routeStatus=layer['route']['status'],
                predictedArea=layer['route']['coveredArea'], predictedCoverage=layer['route']['coverage'])
                for layer in result['layers']],
            record=str(Path(root)/'coverage_runs'/'prediction'/(job['id']+'.json')))
        results.append(record)
        atomic_json(destination, dict(status='complete' if len(results)==len(scenes) else 'running',
            scenes=results, expectedScenes=list(scenes), updatedAt=time.time(), predictionOnly=True))
        print(scene+': saved, heights=20/30/50; native %.2fm; prediction samples %.2fm' %
              (result['world']['resolution'], result['effectiveCellSize']), flush=True)
    return results


def main():
    parser = argparse.ArgumentParser(description='Offline Scene1-6 G/H/F previews; no flight or target detection')
    parser.add_argument('--scenes', nargs='+', choices=SCENES, default=list(SCENES))
    parser.add_argument('--budget', type=budget_argument, default=1800., help='Prediction seconds or unlimited')
    parser.add_argument('--force', action='store_true', help='Recompute compatible previews as well')
    args = parser.parse_args()
    prepare(scenes=args.scenes, budget=args.budget, force=args.force)


if __name__ == '__main__':
    main()
