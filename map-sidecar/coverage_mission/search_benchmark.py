"""Paired 3/5/10 minute search experiments; synthetic runs cannot select a real budget."""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import numpy as np
from .world import demo_world
from .planner import Config
from .search import SearchMission,SearchPolicy
from .search_targets import IdealSyntheticDetector
from .m1.camera_fov import Camera,Pose
from .oracle import analytic_visibility

DEFAULT_BUDGETS=(180,300,600)


def wilson(successes,n,z=1.959963984540054):
    if n<=0:return [0.,1.]
    p=successes/n;den=1+z*z/n
    centre=(p+z*z/(2*n))/den
    margin=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/den
    return [max(0.,centre-margin),min(1.,centre+margin)]


def summarize(rows,min_trials=30,found_floor=.90,false_clear_ceiling=.05,negative_floor=.90):
    groups=[]
    for strategy,budget in sorted(set((r['strategy'],r['budget']) for r in rows)):
        subset=[r for r in rows if r['strategy']==strategy and r['budget']==budget]
        pos=[r for r in subset if r['targetPresent']];neg=[r for r in subset if not r['targetPresent']]
        found=sum(r['outcome']=='found' for r in pos)
        false_clear=sum(r['outcome']=='cleared_no_detection' for r in pos)
        negative=sum(r['outcome']=='cleared_no_detection' for r in neg)
        false_found=sum(r['outcome']=='found' for r in neg)
        found_ci=wilson(found,len(pos));clear_ci=wilson(false_clear,len(pos));negative_ci=wilson(negative,len(neg));false_found_ci=wilson(false_found,len(neg))
        times=[r['searchStoppedAt'] for r in pos if r['outcome']=='found']
        repeats={(r['scenario'],r['pairId'],r['targetPresent']) for r in subset}
        live=all(r.get('sensorMode')=='live-control' and r.get('presenceVerified') is True for r in subset)
        complete=len(repeats)==len(subset) and min(len(pos),len(neg))>=min_trials
        valid=live and complete and found_ci[0]>=found_floor and clear_ci[1]<=false_clear_ceiling and negative_ci[0]>=negative_floor and false_found_ci[1]<=false_clear_ceiling
        valid=valid and all(r.get('deadlineOverrun',0)<=.5 and r.get('constraintViolations',0)==0 and r.get('runStatus')=='complete' for r in subset)
        groups.append(dict(strategy=strategy,budget=budget,positiveTrials=len(pos),negativeTrials=len(neg),
                           foundRate=found/max(1,len(pos)),foundCI95=found_ci,falseClearRate=false_clear/max(1,len(pos)),falseClearCI95=clear_ci,
                           correctNegativeRate=negative/max(1,len(neg)),correctNegativeCI95=negative_ci,
                           falseFoundRate=false_found/max(1,len(neg)),falseFoundCI95=false_found_ci,
                           inconclusiveRate=sum(r['outcome']=='inconclusive' for r in subset)/len(subset),
                           medianFoundSeconds=float(np.median(times)) if times else None,
                           meanCoverage=float(np.mean([r['coverage'] for r in subset])),eligible=bool(valid)))
    recommendations={}
    for strategy in sorted({r['strategy'] for r in rows}):
        eligible=[g for g in groups if g['strategy']==strategy and g['eligible']]
        # All compared budgets must contain the same paired cases. Independent
        # runs use the same seed/start/target, not unequal censored subsets.
        sets=[{(r['scenario'],r['pairId'],r['targetPresent']) for r in rows if r['strategy']==strategy and r['budget']==budget}
              for budget in sorted({r['budget'] for r in rows if r['strategy']==strategy})]
        paired=len(sets)>=3 and all(s==sets[0] for s in sets[1:])
        recommendations[strategy]=min(g['budget'] for g in eligible) if eligible and paired else None
    return dict(groups=groups,recommendedSeconds=recommendations,
                selectionRule=dict(minTrialsPerPresence=min_trials,foundRateLowerCI=found_floor,falseClearUpperCI=false_clear_ceiling,
                                   correctNegativeLowerCI=negative_floor,falseFoundUpperCI=false_clear_ceiling,
                                   confidence='two-sided 95% Wilson',pairedBudgetsRequired=3),
                warning='No recommendation from synthetic sensors, unverifiable absence, insufficient trials or unpaired budgets. Thresholds are proposed engineering criteria, not measured optimal values.')


def run_search_benchmarks(folder,budgets=DEFAULT_BUDGETS,repeats=1,scenarios=('single',),progress=None):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True);rows=[]
    cases=[]
    for scenario in scenarios:
        for seed in range(repeats):
            w=demo_world(scenario,2)
            # Sample positive fixtures on verified ground; use exactly the same
            # positive location for every budget and strategy, including negatives.
            visible=analytic_visibility(w,Camera(),Pose(12,50,22))
            hidden=w.target.ravel()&~visible&(w.points[:,0]>72)&(w.points[:,1]>34)&(w.points[:,1]<66)
            ids=np.flatnonzero(hidden)
            if not len(ids):raise ValueError('No occluded target fixture for this scenario')
            target_cell=int(np.random.default_rng(seed+41).choice(ids))
            for present in (True,False):
                for budget in budgets:
                    for strategy in ('dynamic','lawnmower','rotate'):
                        cases.append((scenario,seed,present,budget,strategy,target_cell))
    np.random.default_rng(20261107).shuffle(cases)
    for scenario,seed,present,budget,strategy,target_cell in cases:
        w=demo_world(scenario,2);detector=IdealSyntheticDetector(w,target_cell if present else None)
        task=dict(id=f'{scenario}-{seed}',description='Synthetic visible ground target',scope='ground')
        mission=SearchMission(w,Config(budget=budget),strategy,detector=detector,task=task,policy=SearchPolicy(scope='ground'))
        started=time.perf_counter()
        while mission.status not in ('complete','error','stopped'):mission.tick()
        path=mission.save(folder);s=mission.search.public();metrics=mission.public()['metrics']
        row=dict(scenario=scenario,pairId=seed,strategy=strategy,budget=budget,targetPresent=present,presenceVerified=True,
                 sensorMode='ideal-synthetic',outcome=s['outcome'],searchReason=s['reason'],searchStoppedAt=s['stoppedAt'],
                 coverage=metrics['coverage'],inspectedCoverage=s['inspectedCoverage'],reviewedCoverage=s['reviewedCoverage'],
                 elapsed=metrics['elapsed'],deadlineOverrun=metrics['deadlineOverrun'],constraintViolations=metrics['constraintViolations'],
                 runStatus=mission.status,wallSeconds=round(time.perf_counter()-started,3),replay=path.name)
        rows.append(row)
        if progress:progress(row)
    report=dict(schema=1,objective='target_search',status='complete',budgets=list(budgets),rows=rows,analysis=summarize(rows),
                protocol='Paired starts/geometry/target/camera/speed/seed across budgets and strategies; independent runs in randomized order; total mission includes return, landing excluded.',
                evidenceLevel='synthetic-regression-only; NOT AirSim target-search acceptance')
    (folder/'search-benchmark.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    with (folder/'search-benchmark.csv').open('w',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',default='coverage_runs/search-benchmark');parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--budgets',nargs='+',type=float,default=list(DEFAULT_BUDGETS))
    parser.add_argument('--analyze',help='JSON list of verified real trial rows; never infers absence from non-detection')
    args=parser.parse_args()
    if args.analyze:
        rows=json.loads(Path(args.analyze).read_text(encoding='utf-8-sig'));print(json.dumps(summarize(rows),ensure_ascii=False,indent=2))
    else:
        if not 1<=args.repeats<=100:parser.error('repeats must be 1..100')
        run_search_benchmarks(args.output,args.budgets,args.repeats,progress=lambda r:print(json.dumps(r,ensure_ascii=False),flush=True))
