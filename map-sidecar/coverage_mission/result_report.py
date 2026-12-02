"""Human-readable results for every search exit, including startup failures."""
import json
import math
from pathlib import Path
import time
import uuid
from .live_feed import atomic


OUTCOMES = {
    'found': '发现目标（视觉多帧确认，尚非独立真值验收）',
    'cleared_no_detection': '达到已验证范围的排查标准，未发现目标',
    'inconclusive': '未确认目标，排查未完成，不能判定区域内无目标',
    'searching': '搜索尚未结束',
}
REASONS = {
    'no_navigable_viewpoint': '候选位置均不满足已知障碍高度、净空或区域边界要求',
    'no_connected_viewpoint': '没有找到同时连通当前位置和返航点的可行候选航线',
    'viewpoints_exhausted': '当前候选视点已观测或没有新增观测价值；不代表整个区域排查完成',
    'planning_time_slice_exhausted': '多次规划计算仍未得到可行视点，保留未完成结论',
    'visual_multiframe_confirmation': '目标通过连续多帧与位置一致性确认',
    'verified_domain_and_review_thresholds': '已验证目标范围满足覆盖与复查阈值',
    'no_feasible_view_or_return_reserve': '当前候选中没有同时满足航线、有效增益和剩余时间约束的新视点',
    'budget_reserved_for_return': '剩余时间需要留给返航，停止新增搜索',
    'time_budget': '达到时间预算',
    'user_stop': '用户中止任务',
    'no_feasible_gain': '当前候选中没有可行的新增覆盖视点',
    'returned_home': '已完成返航',
    'insufficient_return_budget': '剩余时间不足以完成计划返航',
}


def build_result(data=None, *, region=None, task=None, budget=None, error=None,
                 landing=None, landing_error=None, recording_errors=None, record=None):
    data=data or {}; search=data.get('search',{}); metrics=data.get('metrics',{})
    previous=data.get('finalResult',{})
    landing=landing if landing is not None else data.get('landing')
    if error is None:error=previous.get('error')
    landed=landing and landing.get('groundContact') and landing.get('disarmed') and landing.get('apiControl') is False
    if landing_error is None and not landed:landing_error=previous.get('landingError')
    if recording_errors is None:recording_errors=previous.get('recordingErrors',[])
    outcome=search.get('outcome','inconclusive'); status=data.get('status','startup_failed')
    task_info=search.get('task',{})
    reason=search.get('reason') or error or data.get('reason') or 'startup_failed'
    runtime_error=(error if error!='user_stop' else None) or (data.get('reason') if status=='error' else None)
    operation=('startup_failed' if not data else 'error' if runtime_error or landing_error
               else 'stopped' if status=='stopped' else 'completed' if status=='complete' else status)
    total=metrics.get('targetArea'); covered=metrics.get('coveredArea')
    coverage=covered/total if total and covered is not None else None
    remaining=metrics.get('remainingArea')
    history=search.get('history',[])
    trail=data.get('trail',[])
    horizontal=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(trail,trail[1:]))
    result=dict(schema=1,id=data.get('id') or time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8],
                region=task_info.get('region') or region,task=str(task_info.get('id',task or '')),
                operation=operation,outcome=outcome,conclusion=OUTCOMES.get(outcome,outcome),
                reason=reason,reasonText=REASONS.get(reason,reason),error=runtime_error,
                searchStoppedAt=search.get('stoppedAt'),elapsed=metrics.get('elapsed'),
                budget=metrics.get('budget',budget),coveredArea=covered,remainingArea=remaining,
                targetArea=total,coverage=coverage,unknownArea=metrics.get('unknownArea'),
                coverageDomain=metrics.get('coverageDomain','ground'),groundMetrics=data.get('groundMetrics'),
                surfaceVoxels=metrics.get('surfaceVoxels'),
                facadeArea=metrics.get('facadeArea'),unverifiedLowerArea=metrics.get('unverifiedLowerArea'),
                geometryComplete=metrics.get('geometryComplete'),wholeSceneKnownFraction=metrics.get('wholeSceneKnownFraction'),
                processedFrames=search.get('processedFrames',0),failedFrames=search.get('failedFrames',0),
                contextRejectedFrames=sum(h.get('contextVerified') is False for h in history),
                appearanceRejectedFrames=sum(h.get('appearanceVerified') is False for h in history),
                detections=len(search.get('detections',[])),pathLength=metrics.get('pathLength'),
                horizontalPathLength=round(horizontal,3) if trail else None,
                landing=landing,landingError=landing_error,recordingErrors=recording_errors or [],
                landingDiagnostics=data.get('landingDiagnostics',[]),landingRecovery=data.get('landingRecovery',[]),
                record=str(record) if record else None,liveMap='http://127.0.0.1:8770/?follow=cli',
                planningDiagnostics=data.get('planningDiagnostics',[]),
                sectorSurvey=data.get('sectorSurvey'),
                timeProtocol='初始化、起飞和降落单独计时；搜索、识别、规划与返航计入预算。')
    if outcome=='found' and search.get('detections'):
        result['targetPositionENU']=search['detections'][-1].get('pointENU')
    return result


def format_result(r):
    number=lambda value: '未开始 / 未记录' if value is None else f'{value:,.2f}'
    operation={'startup_failed':'启动失败','error':'执行异常','stopped':'用户中止','completed':'流程正常结束'}.get(r['operation'],r['operation'])
    lines=['', '========== 最终搜索结果 ==========',
           f"任务：{r['region']} / {r['task']} | 执行状态：{operation}",
           f"搜索结论：{r['conclusion']} [{r['outcome']}]",
           f"停止原因：{r['reasonText']} [{r['reason']}]",
           f"时间：停止搜索 {number(r['searchStoppedAt'])} s；含返航 {number(r['elapsed'])} / {number(r['budget'])} s",
           '计时口径：'+r['timeProtocol']]
    if r['coverage'] is not None:
        title='三维参考表面观测率' if r.get('coverageDomain')=='observed_3d_surfaces' else '旧版平面投影比例（不代表三维已知）' if r.get('coverageDomain')=='visible_scene_surface_projection' else '地面覆盖'
        lines += [f"{title}：{r['coverage']*100:.3f}% | 已扫 {number(r['coveredArea'])} 平方米 / 总面积 {number(r['targetArea'])} 平方米"]
        if r.get('coverageDomain')=='observed_3d_surfaces':
            lines.append(f"待观测参考表面：{number(r['remainingArea'])} 平方米；缺少几何的平面范围：{number(r['unknownArea'])} 平方米（不在参考表面积分母中，仍为未知）")
        else:lines.append(f"未扫面积：{number(r['remainingArea'])} 平方米（其中未知 / 待校准 {number(r['unknownArea'])} 平方米，仍计入待扫）")
        if r.get('coverageDomain')=='observed_3d_surfaces':
            lines.append(f"已知立面：{number(r.get('facadeArea'))} 平方米；下层待验证：{number(r.get('unverifiedLowerArea'))} 平方米")
            lines.append('全区三维已知率：无法判定（底图只有高程，未完整建模）；参考表面观测率不用于排除目标。')
        if r.get('surfaceVoxels') is not None:lines.append('已观测三维表面体素：'+str(r['surfaceVoxels'])+'；不同高度分开记录')
    else: lines.append('地面覆盖：未开始 / 未记录，不按零覆盖推断目标不存在')
    survey=r.get('sectorSurvey')
    if survey:
        served=[s['id'] for s in survey['sectors'] if s['basicObserved']]
        pending=[s['id'] for s in survey['sectors'] if not s['basicObserved']]
        lines.append('大片区基本观测：%d / %d；已获机会 %s；待观测 %s（不代表该区排查完成）'%(
            survey['servedCount'],survey['totalCount'],', '.join(served) or '无',', '.join(pending) or '无'))
    lines += [f"检测：有效 {r['processedFrames']} 帧，调用失败 {r['failedFrames']} 帧，语境不符拒绝 {r['contextRejectedFrames']} 帧，外观身份未核实 {r.get('appearanceRejectedFrames',0)} 帧",
              f"任务内航程：{number(r['pathLength'])} m，其中水平航程 {number(r['horizontalPathLength'])} m（不包含场景初始化与起飞）"]
    if r.get('targetPositionENU'):lines.append('检测目标位置 ENU：'+json.dumps(r['targetPositionENU']))
    if r['error']:lines.append('执行错误：'+str(r['error']))
    landing=r['landing']
    if r['landingError']:lines.append('降落状态：未完成；'+r['landingError'])
    elif landing:
        ok=landing.get('groundContact') and landing.get('disarmed') and landing.get('apiControl') is False
        lines.append('降落状态：'+('已接地、停桨并释放 API 控制权' if ok else '尚未确认接地、停桨及释放控制权'))
    else:lines.append('降落状态：本次尚未接管无人机，未执行降落' if r['operation']=='startup_failed'
                      else '降落状态：未记录（合成 / 只读模式不执行降落）')
    for message in r['recordingErrors']:lines.append('记录错误：'+message)
    if r['record']:lines.append('任务记录：'+r['record'])
    lines.append('结果地图：'+r['liveMap'])
    return '\n'.join(lines)


def save_result(result,folder):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
    json_path=folder/(result['id']+'-result.json');text_path=folder/(result['id']+'-result.txt')
    atomic(json_path,result)
    text_path.write_text(format_result(result)+'\n',encoding='utf-8')
    return json_path,text_path


def report_record(path,root):
    """Print a prior run without connecting to or moving the simulator."""
    path=Path(path).resolve();data=json.loads(path.read_text(encoding='utf-8'))
    if data.get('schema')!=1 or not data.get('search'):raise ValueError('Expected a search mission recording')
    # Older task JSON was saved before landing; the matching CLI replay may have it.
    if not data.get('landing'):
        identifier=data.get('id','')
        if identifier and Path(identifier).name==identifier and '/' not in identifier and '\\' not in identifier:
            replay=Path(root)/'coverage_runs/cli-live'/identifier/'replay.json'
            if replay.is_file():
                extra=json.loads(replay.read_text(encoding='utf-8'))
                if extra.get('id')==identifier:data['landing']=extra.get('landing')
    result=build_result(data,record=path)
    paths=save_result(result,path.parent)
    print(format_result(result),flush=True)
    print('结果摘要：',str(paths[1]),flush=True)
    return result
