import argparse
import csv
import json
from pathlib import Path
import time
from .world import demo_world
from .mission import Mission
from .planner import Config

def run_benchmarks(folder,budget=120,scenarios=('single','block'),progress=None):
    folder=Path(folder); folder.mkdir(parents=True,exist_ok=True); rows=[]
    for scenario in scenarios:
        for strategy in ('lawnmower','rotate','dynamic'):
            m=Mission(demo_world(scenario),Config(budget=budget),strategy)
            started=time.perf_counter()
            while m.status not in ('complete','error','stopped'):
                m.tick()
                if m.steps>10000: raise RuntimeError('Benchmark step limit')
            file=m.save(folder)
            row=dict(scenario=scenario,strategy=strategy,**m.public()['metrics'],
                     wallSeconds=round(time.perf_counter()-started,3),reason=m.reason,replay=file.name)
            rows.append(row)
            if progress: progress(row)
    report=dict(schema=1,createdAt=time.strftime('%Y-%m-%dT%H:%M:%S'),budget=budget,rows=rows,
        protocol='Same geometry, starting pose, sensor, movement limits and mission-time budget; independent analytic AABB sensor. Synthetic results only.',
        planningTime='Synthetic mission clock includes flight, turning, sensing and measured CPU planning. Live uses wall time. Wall runtime also includes synthetic rendering and logging.')
    (folder/'benchmark.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    with (folder/'benchmark.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--output',default='coverage_runs/benchmark');p.add_argument('--budget',type=float,default=120)
    args=p.parse_args();run_benchmarks(args.output,args.budget,progress=lambda r:print(json.dumps(r,ensure_ascii=False),flush=True))
