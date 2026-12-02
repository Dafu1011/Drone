/* Prediction replay and accepted live-camera evidence are deliberately separate. */
export const clamp = (value, min, max) => Math.min(max, Math.max(min, value));
const numeric = (value, fallback = 0) => Number.isFinite(Number(value)) ? Number(value) : fallback;
export function predictionBudgetSeconds(value) {
  return value === 'unlimited' || value === null ? null : numeric(value, 300);
}
function predictionBudgetText(seconds) {
  return seconds === null ? '不限时' : `${Number(seconds).toLocaleString('zh-CN')} 秒`;
}
const routeStopReasons = {
  'bounded-stop-count-reached': '初选已达到 16 个停靠点',
  'budget-limits-sampled-candidates': '剩余时间无法加入更多视点并返航',
  'limited-sampled-candidate-pool': '当前采样候选已无可加入视点',
  'limited-candidate-pool-in-start-safe-component': '起点安全连通区域内已无可加入视点',
  'no-common-safe-start': '各高度没有共同安全起点',
  'no-safe-navigation-connector': '起点缺少安全导航连接',
};
export function areaOfIds(cells, ids) {
  const unique = new Set(ids || []);
  let area = 0;
  for (const id of unique) area += numeric(cells[id]?.area);
  return area;
}
export function previewAt(route, time) {
  const frames = route?.frames || [];
  const additions = new Set();
  let current = null, snapshot = [];
  for (const frame of frames) {
    const t = numeric(frame.time ?? frame.t ?? frame.pose?.time);
    if (t > time + 1e-6) continue;
    if (frame.cumulativeVisibleCells) {
      snapshot = frame.cumulativeVisibleCells;
      additions.clear();
    } else {
      (frame.visibleCells || []).forEach(id => additions.add(id));
    }
    current = frame;
  }
  const cumulative = new Set(snapshot);
  additions.forEach(id => cumulative.add(id));
  if (!frames.length && time >= numeric(route?.duration)) {
    (route?.visibleCells || []).forEach(id => cumulative.add(id));
  }
  return {visibleCells: [...cumulative], frame: current};
}
export function sceneBounds(result) {
  const b = result?.world?.bounds ?? result?.displayGrid?.bounds ?? [0, 0, 100, 100];
  if (Array.isArray(b)) return b.map(Number);
  return [numeric(b.minX ?? b.xmin), numeric(b.minY ?? b.ymin), numeric(b.maxX ?? b.xmax, 100), numeric(b.maxY ?? b.ymax, 100)];
}
export function cellBounds(cell, size = 2) {
  if (Array.isArray(cell.bounds) && cell.bounds.length === 4) return cell.bounds;
  const side = Math.sqrt(numeric(cell.area, size * size));
  return [cell.x - side / 2, cell.y - side / 2, cell.x + side / 2, cell.y + side / 2];
}
export function percentOf(area, total) { return total > 0 ? clamp(area / total * 100, 0, 100) : 0; }
function cellContains(cell, x, y, resolution) {
  const [w,s,e,n] = cellBounds(cell);
  if (x<w || x>=e || y<s || y>=n) return false;
  if (!cell.runs) return true;
  const row = Math.floor((y-s)/resolution), col = Math.floor((x-w)/resolution);
  for (let i=0;i<cell.runs.length;i+=3) {
    if (cell.runs[i]===row && col>=cell.runs[i+1] && col<cell.runs[i+2]) return true;
  }
  return false;
}
export function displayCellKnown(grid, index, mode) {
  const mask = mode === 'ground' ? grid.known : grid.obstacleKnown;
  if (mask) return Boolean(mask[index]);
  return Number.isFinite((mode === 'ground' ? grid.ground : grid.surface)?.[index]);
}

export function nativeMapLayer(manifest, result, mode, height, variant = 'elevation') {
  if (!manifest || !result || manifest.scene !== result.scene || manifest.status !== 'complete' ||
      !manifest.geometryFingerprint || manifest.geometryFingerprint !== result.geometryFingerprint ||
      manifest.imageRowOrder !== 'north-to-south') return null;
  const bounds = sceneBounds(result), nativeBounds = manifest.bounds;
  if (!Array.isArray(nativeBounds) || nativeBounds.length !== 4 ||
      nativeBounds.some((value, index) => !Number.isFinite(value) || Math.abs(value - bounds[index]) > 1e-5) ||
      !(manifest.resolution > 0) || !Number.isInteger(manifest.width) || manifest.width < 1 ||
      !Number.isInteger(manifest.height) || manifest.height < 1) return null;
  if (mode === 'ground' && variant === 'review') return manifest.rasters?.GReview?.image === 'G-review.png' ? 'G-review' : null;
  if (mode === 'ground') return variant === 'domain' ? manifest.rasters?.GDomain?.image === 'G-domain.png' ? 'G-domain' : null : manifest.rasters?.G?.image === 'G.png' ? 'G' : null;
  if (mode === 'obstacle') return variant === 'relative' ? manifest.rasters?.HRelative?.image === 'H-relative.png' ? 'H-relative' : null : manifest.rasters?.H?.image === 'H.png' ? 'H' : null;
  if (mode !== 'flyable') return null;
  const options = result.options || result.parameters || result.settings || result.config || {};
  if (!Number.isFinite(options.clearance) || !Number.isFinite(manifest.clearance) || Math.abs(options.clearance - manifest.clearance) > 1e-6) return null;
  const selected = manifest.layers?.find(item => item.heightAboveDatum === Number(height));
  const name = `F-${Number(height)}m`;
  return selected?.image === `${name}.png` ? name : null;
}

export const workflowSteps = [
  ['三类地图', 'ground', '保留 G 地面候选、H 障碍几何与 F 可飞空间；背景影像和几何网格分别计量。'],
  ['部署 A 点', 'ground', 'A 是带面积权重的待观测地面样本。标记实际代表点和单元边界，未知单元不作为可见证据。'],
  ['部署 P 点', 'flyable', '在当前高度的安全空域布置候选观察点。蓝点为初始点，紫环为自适应补点，橙菱形为关键点。'],
  ['P → A 视野', 'currentView', '根据相机距离、朝向与俯仰计算视场。开启遮挡判断时，再沿相机到地面点的视线检查障碍。'],
  ['A ← P 机会', 'opportunity', '每个 A 能被多少个不同 P 看见；同一点的多个朝向不重复计数。0 代表当前有限候选未找到可见视点，并非永久不可见。'],
  ['自适应补点', 'opportunity', '在低观察机会区域周边提出安全 P，重新计算视野；保留产生新增面积或稀缺区域机会的点，列明拒绝原因。'],
  ['互补关键点', 'opportunity', '按互补覆盖筛选关键 P，展示新增面积、重复面积和代价。冗余候选仍可能因航程较短在路线阶段有价值。'],
  ['连续航段', 'route', '连接关键观察点，并逐段复核原生障碍和安全间距。沿途采样累计可见集合，新增面积去重。点击航段可高亮。'],
  ['预算航线', 'route', '在总时间约束内结合新增面积、转向、停留和返程安排航线。此处展示启发式选择依据，不宣称全局最优。'],
  ['执行与更新', 'live', '实际相机深度证据独立更新；绿色已观测、黄色当前遮挡、蓝色上下层未确认、紫色成像质量不足、灰色几何未知。'],
];
export function opportunityClass(count, known = true) {
  if (!known) return 'unknown';
  return String(Math.min(4, Math.max(0, Math.floor(numeric(count)))));
}
export function opportunityHistogram(cells, counts) {
  const bins = ['0', '1', '2', '3', '4+', 'unknown'].map(key => ({key, count: 0, area: 0}));
  for (let i = 0; i < (cells || []).length; i++) {
    const cell = cells[i], key = opportunityClass(counts?.[i], cell.known !== false && cell.known !== 0);
    const bin = bins[key === 'unknown' ? 5 : Number(key)]; bin.count++; bin.area += numeric(cell.area);
  }
  return bins;
}
export function workflowSnapshot({result, layerIndex = 0, manifest, view, live, step = 1, opportunitySource = 'all', segmentSource = 'final', now = Date.now()} = {}) {
  const layer = result?.layers?.[layerIndex], cells = result?.cells || [], route = layer?.route || {}, analysis = layer?.analysis;
  const output = {step, ready: !!layer, fields: [], columns: [], rows: [], note: '', source: '预测计算'};
  const field = (name, value, unit = '') => output.fields.push([name, value, unit]);
  if (!layer) { output.note = '等待该场景预测完成；尚未生成的中间结果不会推断为已完成。'; return output; }
  const candidates = layer.candidates || [], known = cells.filter(c => c.known !== false && c.known !== 0);
  const number = value => Number.isFinite(value) ? value : null;
  if (step === 1) {
    field('原生几何', manifest?.resolution ?? result.world?.resolution, 'm/格'); field('场景面积', result.regionArea ?? result.roiArea, 'm²');
    field('候选地面', result.targetArea, 'm²'); field('地面几何已知', result.knownTargetArea, 'm²'); field('航线可用空域', layer.safeArea, 'm²');
    output.note = 'G/H/F 是规划基础图；可飞空间、预测可见和实际已观测使用不同图层。顶部高程不等于建筑相对地面高度。';
  } else if (step === 2) {
    field('A 样本数', cells.length, '个'); field('几何已知样本', known.length, '个'); field('含未知的样本', cells.length - known.length, '个');
    field('预测采样间距', result.effectiveCellSize, 'm'); field('总面积权重', cells.reduce((a, c) => a + numeric(c.area), 0), 'm²');
    output.note = '采样点是单元内的实际地面代表点。边界内可能混有非地面或未知，面积按原生候选地面累计，不把整个粗单元当作已观测。';
  } else if (step === 3) {
    field('候选 P', candidates.length, '个'); field('初始 P', candidates.filter(c => c.sampling !== 'adaptive-gap').length, '个');
    field('自适应 P', candidates.filter(c => c.sampling === 'adaptive-gap').length, '个'); field('起点可达', candidates.filter(c => c.reachableFromStart === true).length, '个'); field('实际候选间距', layer.effectiveSpacing, 'm');
    output.columns = ['P 编号', '来源', 'ENU 高度 / m', '起点可达', '关键点'];
    output.rows = candidates.map(c => ({candidate: c.id, values: [c.id, c.sampling === 'adaptive-gap' ? '自适应' : '初始', c.z, c.reachableFromStart === true ? '是' : c.reachableFromStart === false ? '否' : '未记录', c.keySelected ? `#${c.keyRank}` : '—']}));
    output.note = '可见性与从起点可达性分别计算；孤立安全区域中的 P 不会自动成为可执行航线。';
  } else if (step === 4) {
    output.ready = !!view;
    const selected=candidates.find(c=>c.id===view?.candidate)||candidates.find(c=>Math.hypot(c.x-view?.pose?.x,c.y-view?.pose?.y)<.05);
    field('当前 P', selected?.id ?? null); field('当前朝向预测可见', view ? areaOfIds(cells, view.visibleCells) : null, 'm²');
    field('该 P 多朝向可见并集', selected?areaOfIds(cells,selected.visibleCells):null,'m²');
    if (result.options?.cameraOcclusion === false) field('视场内遮挡', '已忽略');
    else field('视场内遮挡', view ? areaOfIds(cells, view.blockedCells) : null, 'm²');
    field('视场内未知', view ? areaOfIds(cells, view.unknownCells) : null, 'm²');
    field('超出距离', view?.outsideRangeCells ? areaOfIds(cells, view.outsideRangeCells) : null, 'm²'); field('范围内但视场外', view?.outsideFovCells ? areaOfIds(cells, view.outsideFovCells) : null, 'm²');
    field('水平 FoV', result.options?.hfov, '°'); field('最大距离', result.options?.maxRange, 'm');
    output.note = view ? `朝向 ${numeric(view.pose?.yaw).toFixed(1)}°；俯仰 ${numeric(view.pose?.pitch).toFixed(1)}°。点击 P 可更换视点，调节虚拟相机不增加实测面积。` : '选择一个候选 P 后读取实际计算的视野集合。';
  } else if (step === 5) {
    const reachable = opportunitySource === 'reachable', counts = reachable ? analysis?.reachableOpportunity : layer.opportunity;
    output.ready = Array.isArray(counts);
    const bins = !output.ready ? [] : reachable ? analysis?.reachableOpportunityBins || opportunityHistogram(cells, counts) : analysis?.opportunityBins || opportunityHistogram(cells, counts);
    output.columns = ['不同 P 的观察机会', 'A 单元数', '面积权重 / m²']; output.rows = bins.map(b => ({values: [b.key === 'unknown' ? '含未知的评估单元' : b.key === '4+' ? '≥ 4' : b.key, b.count, b.area]}));
    field(reachable ? '起点可达 P 的可见并集' : '全部 P 的可见并集', output.ready ? cells.reduce((sum,c,i)=>sum+(numeric(counts[i])>0 ? numeric(c.area) : 0),0) : null, 'm²');
    field('原生候选地面未知面积', Number.isFinite(result.targetArea) && Number.isFinite(result.knownTargetArea) ? Math.max(0,result.targetArea-result.knownTargetArea) : null, 'm²');
    output.note = output.ready ? '同一 P 的多个朝向只计一次观察机会。面积按候选地面成员加权，零机会表示当前采样的视点均未预测可见。未知面积留在分母内。' : '该历史结果缺少起点可达机会数据，可重新计算。';
  } else if (step === 6) {
    const trials = analysis?.adaptiveTrials; output.ready = Array.isArray(trials);
    field('尝试补点', trials?.length ?? null, '个'); field('接受', trials?.filter(t => t.accepted).length ?? null, '个'); field('拒绝', trials?.filter(t => !t.accepted).length ?? null, '个');
    if(trials?.length){field('补点前可见并集',trials[0].beforeVisibleArea,'m²');field('补点后可见并集',trials.at(-1).afterVisibleArea,'m²');}
    output.columns = ['P / 提议位置', '判定', '新增 / m²', '稀缺区域 / m²', '原因'];
    output.rows = (trials || []).map(t => ({candidate: t.accepted ? t.candidateId : null, values: [t.candidateId ?? `${numeric(t.x).toFixed(1)}, ${numeric(t.y).toFixed(1)}`, t.accepted ? '接受' : '拒绝', t.newArea, t.scarceArea, t.reason]}));
    output.note = output.ready ? '新增面积按当前已选 P 并集去重；未知地面不冒充新增可见区域。图上叉号表示未保留提议。' : '该历史预测未保存补点过程，请重新计算生成明细。';
  } else if (step === 7) {
    const selection = analysis?.keySelection; output.ready = !!selection;
    field('关键 P', selection?.selectedIds?.length ?? null, '个'); field('全部候选', candidates.length, '个');
    output.columns = ['P', '关键排序', '多朝向新增并集 / m²', '重复 / m²', '往返位置参考 / s', '排序比值 / m²·s⁻¹', '原因'];
    output.rows = (selection?.ranked || []).map(r => ({candidate:r.candidateId, values:[r.candidateId,r.rank,r.marginalArea,r.overlapArea,r.estimatedSeconds,r.score,r.reason]}));
    output.note = selection ? '此处按潜在多朝向并集做互补排序。“往返位置参考”仅为起点往返平移时间加 1 秒基准，不含看完这些朝向所需的转向与停留；起点显示 1 秒不表示 1 秒能观测全部并集，排序比值不是实际扫描速度。实际单朝向观察、转向、停留及返程时间以步骤 8 / 9 为准。' : '该历史记录缺少互补筛选明细，请重新计算。';
  } else if (step === 8) {
    output.ready = Array.isArray(route.legs); field('连续航段', route.legs?.length ?? null, '段');
    field('原生安全校验通过', route.legs?.filter(l => l.safeVerified === true).length ?? null, '段'); field('全程距离', route.distance, 'm');
    field('起点初始预测面积',route.initialObservedArea,'m²');
    if(route.legs){field('转向时间',route.legs.reduce((s,l)=>s+numeric(l.turnSeconds),0),'s');field('观测停留',route.legs.reduce((s,l)=>s+numeric(l.observationSeconds),0),'s');}
    output.columns = ['航段', 'P → P', '用时 / s', '距离 / m', '沿途新增 / m²', '朝向 / 俯仰', '安全校验'];
    output.rows = (route.legs || []).map((l, i) => ({leg:i, values:[`${i + 1}${l.isReturn ? ' · 返程' : ''}`, `${l.fromCandidate} → ${l.toCandidate}`, number(l.endTime - l.startTime), l.distance, l.newArea, `${numeric(l.yaw)}° / ${numeric(l.pitch)}°`, l.safeVerified ? '通过' : '未通过']}));
    output.note = output.ready ? '点击行会高亮对应航段，并将预测时间轴定位到段末。沿途可见性按采样评估，不是连续每一帧的真实观测。' : '该历史记录缺少逐段明细，请重新计算；原紫色路线仍是历史预测。';
    field('安全导航节点',analysis?.navigation?.freeNodes,'个');field('导航连接边',analysis?.navigation?.undirectedEdges,'条');
    if(segmentSource==='candidates'){
      const segments=analysis?.candidateSegments;output.ready=Array.isArray(segments);
      output.columns=['候选段','P → P','距离 / m','沿途可见并集 / m²','采样帧','最终使用','安全校验'];
      output.rows=(segments||[]).map((s,index)=>({candidateSegment:index,values:[index+1,`${s.fromCandidate} → ${s.toCandidate}`,s.distance,s.predictedVisibleArea,s.sampledFrames,s.usedInFinalRoute?'是':'否',s.safeVerified?'通过':'未通过']}));
      output.note=output.ready?'此表仅包含本轮实际评估过的候选连续航段，非全部可能路径。点击行可查看候选连线；相同端点的不同相机方向分别评估。各段可见并集存在重复，不能相加当作任务覆盖。':'该记录未保存候选航段，需重新计算。';
    }
  } else if (step === 9) {
    const budget = route.budget === undefined ? result.options?.budget : route.budget;
    field('时间预算', budget === null ? '不限时' : budget, budget == null ? '' : 's');
    field('预计全程', route.duration, 's');
    if (budget !== null) field('剩余预算', route.budgetRemaining, 's');
    if (Number.isInteger(route.budgetRejectedInsertions)) field('初选因超时排除的插入方案', route.budgetRejectedInsertions, '个');
    field('路线预测覆盖并集', route.coveredArea, 'm²'); field('观测停靠', route.visits, '次'); field('含返程', route.returnIncluded === true ? '是' : '未确认');
    if (route.occlusionCheck) field('同航线计入遮挡后', route.occlusionCheck.coveredArea, 'm²');
    output.columns = ['插入轮次', 'P', '新增 / m²', '增加耗时 / s', '评分 / m²·s⁻¹', '当轮总时长 / s'];
    output.rows = (route.decisionTrace || []).map(r => ({candidate:r.candidateId, values:[r.iteration,r.candidateId,r.marginalArea,r.addedSeconds,r.score,r.estimatedDuration]}));
    output.note = `初选停止原因是${routeStopReasons[route.stopReason] || route.stopReason || route.status || '未记录'}。表格记录初选，紫线显示局部优化后的航线。${route.decisionTrace ? '' : '历史记录未保存决策明细，可重新计算。'}`;
  } else if (step === 10) {
    const validity = liveSnapshotValidity(live, result.scene, now); output.ready = validity.valid;
    output.source = validity.historical ? '历史仿真实测' : validity.frozen ? '降落前末帧实测' : validity.valid ? '当前相机实测' : '等待有效实测';
    if (!validity.valid) { output.note = `${validity.reason}。点击流程步骤不会连接或控制无人机；上方实时控制区可显式连接。`; return output; }
    const metrics = live.evidence.metrics;
    field('有效深度帧', metrics.frames, '帧'); field('累计已观测地面', metrics.coveredArea, 'm²'); field('候选地面分母', metrics.targetArea, 'm²');
    field('上层已见 / 下层未确认', metrics.blueArea, 'm²'); field(validity.recorded ? '末帧质量不足' : '当前质量不足', metrics.qualityLimitedArea ?? '旧记录未统计', metrics.qualityLimitedArea == null ? '' : 'm²');
    field(validity.recorded ? '末帧遮挡' : '当前遮挡', metrics.currentBlockedArea, 'm²'); field('几何或本帧深度未确认', metrics.currentUnknownArea, 'm²');
    const quality = live.evidence.qualityThresholds || {};
    field('预测水平 FoV', result.options?.hfov, '°'); field('实际水平 FoV', live.cameraSettings?.hfov, '°');
    output.columns = ['观测质量参数', '值']; output.rows = Object.entries(quality).map(([key,value])=>({values:[key, typeof value === 'object' ? JSON.stringify(value) : value]}));
    const differs = Number.isFinite(live.cameraSettings?.hfov) && Number.isFinite(result.options?.hfov) && Math.abs(live.cameraSettings.hfov-result.options.hfov)>1;
    output.note = `${validity.recorded ? '颜色来自任务的最后一帧有效深度观测。' : '颜色来自最新通过验证的真实深度帧。'}${differs ? '实际相机 FoV 与预测不同，二者覆盖范围不能直接等同；原预测未自动改写。' : ''}紫色仅表示深度已支持该地面但 GSD / 入射角未达阈值，不包含 RGB 模糊或识别置信度。旧记录没有质量字段时不按零处理。`;
  }
  return output;
}

export function observationTimestamp(snapshot) {
  const value = snapshot?.timestamp ?? snapshot?.observedAt ?? snapshot?.stamp ?? snapshot?.evidence?.timestamp ?? snapshot?.evidence?.stamp;
  if (value == null || value === '') return NaN;
  const number = typeof value === 'number' ? value : Number(value);
  return Number.isFinite(number) ? (number < 1e12 ? number * 1000 : number) : Date.parse(value);
}
export function validLivePose(pose) {
  return !!pose && ['x', 'y', 'z'].every(key => typeof pose[key] === 'number' && Number.isFinite(pose[key]));
}
export function nativeCellBounds(grid, index) {
  const b = grid?.bounds, width = Number(grid?.width), height = Number(grid?.height), resolution = Number(grid?.resolution);
  if (!Array.isArray(b) || b.length !== 4 || !b.every(Number.isFinite) || !Number.isInteger(width) || !Number.isInteger(height) || width < 1 || height < 1 || !(resolution > 0) || b[2] <= b[0] || b[3] <= b[1] || !Number.isInteger(index) || index < 0 || index >= width * height) return null;
  const x = b[0] + index % width * resolution, y = b[1] + Math.floor(index / width) * resolution;
  return [x, y, Math.min(x + resolution, b[2]), Math.min(y + resolution, b[3])];
}
export function liveSnapshotValidity(snapshot, scene, now = Date.now(), maxAgeMs = 6000) {
  const stamp = observationTimestamp(snapshot), ageMs = now - stamp;
  const matchesScene = snapshot?.scene === scene;
  const fresh = Number.isFinite(ageMs) && ageMs >= -2000 && ageMs <= maxAgeMs;
  const landing = snapshot?.landing;
  const landed = landing?.confirmed === true || (landing?.groundContact === true && landing?.disarmed === true && landing?.apiControl === false);
  const historical = ['complete', 'disconnected'].includes(snapshot?.status) && snapshot?.flightActive !== true && landed;
  const poseValid = validLivePose(snapshot?.vehiclePose);
  const cameraValid = validLivePose(snapshot?.cameraPose) && Number.isFinite(snapshot?.cameraSettings?.hfov) && snapshot.cameraSettings.hfov > 0 && snapshot.cameraSettings.hfov < 180 && Number(snapshot.cameraSettings.width) > 0 && Number(snapshot.cameraSettings.height) > 0;
  const evidence = snapshot?.evidence, grid = evidence?.grid;
  const hasFrame = Number(evidence?.metrics?.frames ?? snapshot?.metrics?.frames) > 0;
  const evidenceValid = !!nativeCellBounds(grid, 0) && hasFrame && (!evidence.sessionId || !snapshot?.sessionId || evidence.sessionId === snapshot.sessionId);
  const frozen = (snapshot?.status === 'ownership_unconfirmed' || snapshot?.flightActive === true && ['landing', 'landing_failed'].includes(snapshot.status))
    && (Number.isFinite(snapshot.landingStartedAt) || snapshot.observation?.reason === 'mission evidence finalized');
  const recorded = historical || frozen;
  const sensorStamp = observationTimestamp({timestamp: snapshot?.sensorTimestamp});
  const rgbStamp = observationTimestamp({timestamp: snapshot?.rgbTimestamp});
  const streamAvailable = snapshot?.connected === true && matchesScene && !historical;
  const recent = time => Number.isFinite(time) && now - time >= -2000 && now - time <= maxAgeMs;
  const sensorFresh = streamAvailable && recent(sensorStamp);
  const sensorWithoutDepth = sensorFresh && poseValid && cameraValid && snapshot.observation?.accepted === false
    && snapshot.observation.reason === 'DepthPlanar frame has no valid finite samples';
  const valid = (recorded || !!snapshot?.connected && fresh) && matchesScene && poseValid && cameraValid && evidenceValid;
  // Older servers only publish the accepted observation timestamp. Their image response still has to pass its own age and session checks.
  const rgbFresh = streamAvailable && cameraValid && ('rgbTimestamp' in snapshot || 'rgbFrameStamp' in snapshot
    ? recent(rgbStamp) && Number(snapshot.rgbFrameStamp) > 0 : valid && fresh && !frozen && snapshot.observation?.accepted !== false);
  const poseFresh = streamAvailable && poseValid && (sensorFresh || !recorded && fresh);
  const reason = !matchesScene ? '场景不匹配，实测图层已隐藏' : historical ? '已结束 · 历史实测' : !snapshot?.connected ? '未连接' : frozen ? '降落前实测已冻结' : sensorWithoutDepth ? '相机在更新，当前位置没有有效深度' : !fresh ? '观测已过期，等待新相机帧' : !poseValid ? '等待有效真实位姿' : !cameraValid ? '等待有效真实相机位姿与参数' : !evidenceValid ? '等待有效相机观测' : '';
  return {valid, fresh, historical, frozen, recorded, matchesScene, poseValid, poseFresh, cameraValid, evidenceValid, sensorWithoutDepth, sensorFresh, rgbFresh, rgbStamp, sensorStamp, ageMs, stamp, reason};
}

export function liveStopControl(snapshot, command) {
  const status = snapshot?.status, starting = ['start', 'execute'];
  const ownershipUnknown = status === 'ownership_unconfirmed';
  const active = ownershipUnknown || snapshot?.flightActive || starting.includes(command) || starting.includes(snapshot?.commandPending) ||
    ['preflight', 'starting', 'planning', 'running', 'paused'].includes(status);
  const pending = [command, snapshot?.commandPending].some(value => ['stop', 'disconnect'].includes(value));
  let label = '停止 · 返航降落';
  if (status === 'landing_failed') label = snapshot.landingRetryMode === 'landing' ? '重试降落' : '重试返航降落';
  if (ownershipUnknown) label = '重新核实控制权';
  return {label,
    disabled: !active || pending || status === 'returning' || status === 'landing'};
}

function interruptedRouteLabel(live) {
  if (live?.routeExecution?.status !== 'interrupted') return '';
  const reason = live.stopReason || live.routeExecution.stopReason;
  return ['user-stop', 'user-disconnect'].includes(reason) ? '航线已按指令停止' : '航线中断';
}

export function liveLandingMessage(live) {
  const landed = live?.landing;
  const route = live?.routeExecution;
  const outcome = [];
  const interruption = interruptedRouteLabel(live);
  if (interruption) {
    const {completedFrames: done, totalFrames: total} = route;
    const hasCount = Number.isInteger(done) && Number.isInteger(total) && total > 0 && done >= 0 && done <= total;
    outcome.push(hasCount ? `${interruption}，已完成 ${done}/${total} 个执行帧。` : `${interruption}。`);
  }
  const collision = 'AirSim collision detected';
  const executionAlarm = live?.executionError === collision, returnAlarm = live?.returnError === collision;
  if (returnAlarm) {
    // A return-only failure can also populate executionError with the same text.
    const stoppedOnError = (live.stopReason || route?.stopReason) === 'execution-error';
    outcome.push(executionAlarm && stoppedOnError ? '执行和返航阶段均收到碰撞报警。' : '返航阶段收到碰撞报警。');
  } else if (executionAlarm) outcome.push('执行阶段收到碰撞报警。');
  if (['complete', 'disconnected'].includes(live?.status) && !live.flightActive && !live.controlAcquisitionPending &&
      landed?.groundContact === true && landed.disarmed === true && landed.apiControl === false) {
    const parts = [...outcome, '已确认接地、停桨并释放 API 控制权。'];
    if (live.connectionError) parts.push(`相机采集已停止，关闭连接时发生异常（${live.connectionError}）。`);
    else if (closedObservation(live)) parts.push('相机已断开，当前显示历史实测。');
    else if (live.connected === false) parts.push('相机已断开，正在保存历史实测。');
    else parts.push('只读相机会话仍在连接。');
    if (live.executionError === 'Prediction planning exceeded its bounded time allowance')
      parts.push('上次飞行因重规划超时而结束。');
    else if (live.executionError && !executionAlarm) parts.push(`上次航线执行异常（${live.executionError}）。`);
    if (live.returnError && !returnAlarm && live.returnError !== live.executionError) parts.push(`上次返航异常（${live.returnError}）。`);
    return parts.join(' ');
  }
  const recovery = ['returning', 'landing', 'landing_failed', 'ownership_unconfirmed'].includes(live?.status);
  if (!recovery && !live?.executionError && !live?.returnError) return '';
  const parts = [...outcome];
  if (live.executionError && !executionAlarm) parts.push(`航线执行异常：${live.executionError}`);
  else if (!interruption && live.stopReason === 'user-stop') parts.push('已收到停止指令。');
  if (live.returnError && !returnAlarm && live.returnError !== live.executionError) parts.push(`返航异常：${live.returnError}`);
  if (live.status === 'returning') parts.push('正在返航。');
  else if (recovery && live.landingProgress) parts.push(`${live.status === 'landing_failed' ? '上次降落进度' : '降落进度'}：${live.landingProgress}`);
  const error = live.landing?.error || live.error;
  if (error && error !== live.executionError && error !== live.returnError) parts.push(error === 'Ground contact was not confirmed; hover retained'
    ? '未确认接地，控制器保持悬停。' : error);
  if (live.status === 'ownership_unconfirmed' || live.status === 'landing_failed' && live.flightActive)
    parts.push(`可点击“${liveStopControl(live).label}”。`);
  return parts.join(' ');
}
export function liveEvidenceStates(evidence) {
  const grid = evidence?.grid;
  if (!nativeCellBounds(grid, 0)) return {states: new Uint8Array(), seen: new Set(), blocked: new Set(), quality: new Set()};
  const count = grid.width * grid.height;
  const ids = values => new Set((Array.isArray(values) ? values : []).filter(id => Number.isInteger(id) && id >= 0 && id < count));
  const seen = ids(evidence.seenCells), blocked = ids(evidence.blockedCells), visible = ids(evidence.visibleCells), quality = ids(evidence.qualityLimitedCells);
  const states = new Uint8Array(count); states.fill(1);
  if (Array.isArray(evidence.states) && evidence.states.length === count) {
    evidence.states.forEach((value, index) => { if ([0, 1, 2, 3, 4, 6].includes(value)) states[index] = value; if (value === 2) seen.add(index); if (value === 3) blocked.add(index); });
  }
  ids(evidence.unknownCells).forEach(id => { states[id] = 4; });
  ids(evidence.blueCells).forEach(id => { states[id] = 6; });
  quality.forEach(id => { if (![0, 3, 4, 6].includes(states[id])) states[id] = 5; });
  visible.forEach(id => seen.add(id));
  blocked.forEach(id => { states[id] = 3; });
  seen.forEach(id => { states[id] = 2; });
  return {states, seen, blocked, quality};
}
export function actualGroundCoverage(snapshot) {
  const metrics = snapshot?.evidence?.metrics || {};
  if (!Number.isFinite(metrics.coveredArea) || !Number.isFinite(metrics.targetArea) || metrics.targetArea <= 0) return null;
  return percentOf(metrics.coveredArea, metrics.targetArea);
}
export function liveStartSettings({budget = 300, speed = 2, height = 30, clearance = 3, maxAltitude = 60} = {}) {
  const number = (value, fallback) => value === '' || value == null ? fallback : numeric(value, fallback);
  return {budget: number(budget, 300), speed: clamp(number(speed, 2), 1, 3), height: number(height, 30), clearance: clamp(number(clearance, 3), 1, 6), maxAltitude: clamp(number(maxAltitude, 60), 10, 60)};
}

export function parkedGroundMessage(live, scene, clearance = 3) {
  if (!live || live.scene !== scene || !['readonly', 'error'].includes(live.status) ||
      live.flightActive || live.controlAcquisitionPending) return '';
  const warning = live.groundWarning;
  if (live.connected && warning && liveStartSettings({clearance}).clearance === warning.clearance) {
    const cause = warning.obstacleConflict ? '起点周边的障碍可能挡住垂直起飞。' : '机体高度与地图地面高度不符。';
    return `${cause}机体高度 ${warning.bodyHeight.toFixed(2)} 米，地面高度 ${warning.groundHeight.toFixed(2)} 米，周边 ${warning.clearance} 米范围内的障碍上界为 ${warning.obstacleUpper.toFixed(2)} 米。可继续只读观测或重新计算预测。`;
  }
  if (live.status === 'error' && (live.takeoffRefusal || live.error?.startsWith('起飞前地面校验未通过。'))) {
    return `上次航线未起飞。${live.takeoffRefusal?.message || live.error}`;
  }
  return '';
}

export function prepareParkedStart(live, scene, clearance) {
  return Boolean(live) && live.scene === scene && live.status === 'readonly' && live.connected === true &&
    live.parkedSetupAvailable === true && Boolean(live.sessionId) && live.insideScene === true && live.vehicleLanded === true &&
    !live.flightActive && !live.commandPending && !live.controlAcquisitionPending &&
    !live.externalControllerActive && live.controllerAvailable !== false &&
    live.groundWarning?.clearance === liveStartSettings({clearance}).clearance;
}

function observationTimedOut(live) {
  return !live?.flightActive && !live?.controlAcquisitionPending &&
    ['readonly', 'error', 'disconnected'].includes(live?.status) &&
    [live.error, live.connectionError].some(value => typeof value === 'string' && /request timed out/i.test(value));
}

export function savedRouteExecutionSettings({id, result, layerIndex, scene, live, settings, pollError, now = Date.now()}) {
  if (pollError) throw new Error(pollError);
  if (observationTimedOut(live)) throw new Error('AirSim 观测请求超时，请重新连接实时观测。');
  if (!id || result?.id !== id || result?.scene !== scene) throw new Error('当前预测记录已变化，请等待加载完成后再执行。');
  if (!Number.isInteger(layerIndex) || !result.layers?.[layerIndex]) throw new Error('请选择有效的预测高度层。');
  const selected = result.layers[layerIndex];
  if (!Array.isArray(selected.route?.frames) || selected.route.frames.length < 2 || !selected.route.frames.some(frame => !['start', 'complete'].includes(frame.kind))) throw new Error('当前高度没有可执行的紫色航线，请先重新计算预测。');
  const groundMessage = parkedGroundMessage(live, scene, settings?.clearance);
  const parkedSetup = prepareParkedStart(live, scene, settings?.clearance);
  if (groundMessage && !parkedSetup) throw new Error(groundMessage);
  const valid = liveSnapshotValidity(live, scene, now);
  // Ground setup has its own preflight depth check at the new position.
  const canPrepare = valid.sensorWithoutDepth && (live.insideScene === false || parkedSetup) && live.status === 'readonly'
    && !!live.sessionId && (!live.evidence?.sessionId || live.evidence.sessionId === live.sessionId);
  if ((!valid.valid && !canPrepare) || valid.historical || !live?.connected) throw new Error('请先连接当前场景的真实相机。');
  if (live.flightActive || live.controlAcquisitionPending || live.commandPending || activeLivePhases.includes(live.status) || live.externalControllerActive || live.controllerAvailable === false) throw new Error('无人机正在执行其他指令，不能启动第二条航线。');
  // The immutable preview ID and layer identify the visible purple line. The
  // preview's estimated 5 m/s is never substituted for actual execution speed.
  const payload = {id, layer: layerIndex, scene, sessionId: live.sessionId,
    ...liveStartSettings({...settings, height: selected.height})};
  if (live.insideScene === false || parkedSetup) payload.prepareSceneStart = true;
  return payload;
}

const activeLivePhases = ['connecting', 'preflight', 'starting', 'planning', 'running', 'paused', 'returning', 'landing', 'landing_failed', 'ownership_unconfirmed'];

export function activeRunSettings(live) {
  // Show active settings only once the worker has validated this run's start.
  if (!live?.runId || !live.preflight || !activeLivePhases.includes(live.status)) return null;
  return live.settings || null;
}

export function savedRouteBudgetNotice(live, {id, scene, layerIndex, settings}) {
  if (live?.executionMode !== 'saved-route' || !live.error?.startsWith('Saved purple route needs at least ')) return '';
  const execution = live.routeExecution;
  const required = execution?.requiredBudget, submitted = live.budget;
  if (!Number.isFinite(submitted) || !Number.isFinite(required) || submitted >= required) return '';

  const previous = `上次紫色航线起飞前检查未通过。提交预算 ${submitted} 秒，含返航余量至少需要 ${required} 秒。`;
  const sameRoute = live.scene === scene && execution.sourceId === id && execution.sourceLayer === layerIndex;
  const sameSettings = ['speed', 'clearance', 'maxAltitude'].every(key => Number(settings[key]) === live.settings?.[key]);
  if (!sameRoute || !sameSettings) return `${previous} 当前航线或飞行参数已变化，执行时会重新核算。`;
  const budget = Number(settings.budget);
  if (!Number.isFinite(budget) || budget < 60 || budget > 1800) return `${previous} 请输入 60 至 1800 秒的执行预算。`;
  if (budget < required) {
    const gap = (required - budget).toLocaleString('zh-CN', {useGrouping: false});
    return `${previous} 当前选择 ${budget} 秒，按上次估算还差 ${gap} 秒。`;
  }
  return `${previous} 当前选择 ${budget} 秒，已达到上次估算的最低预算。执行时会重新核算。`;
}

function observationEnded(snapshot) {
  return (['complete', 'disconnected'].includes(snapshot?.status) || snapshot?.status === 'error' && snapshot.takeoffRefusal) && snapshot.connected === false &&
    !snapshot.flightActive && !snapshot.controlAcquisitionPending;
}

function closedObservation(snapshot) {
  return observationEnded(snapshot) && snapshot.workerActive === false && !snapshot.commandPending;
}

export function liveConnectionAction(snapshot, scene, {fresh = true} = {}) {
  if (snapshot?.flightActive || snapshot?.controlAcquisitionPending || snapshot?.commandPending ||
      activeLivePhases.includes(snapshot?.status) || observationEnded(snapshot) && snapshot.workerActive) return null;
  if (!snapshot?.sessionId) return 'connect';
  if (snapshot.status === 'readonly' && snapshot.connected && snapshot.scene === scene && fresh && !snapshot.groundWarning && !observationTimedOut(snapshot)) return null;
  if (!['readonly', 'complete', 'error', 'disconnected'].includes(snapshot.status)) return null;
  return snapshot.workerActive || snapshot.connected ? 'reconnect' : 'connect';
}

export async function reconnectLiveObservation({request, payload, scene, onSnapshot = () => {},
  now = Date.now, wait = ms => new Promise(resolve => setTimeout(resolve, ms)), timeoutMs = 10000}) {
  // Called only by an explicit click. Reconnection never sends start or stop.
  const connection = {...payload};
  let snapshot = await request('live/state');
  const action = liveConnectionAction(snapshot, scene, {fresh: liveSnapshotValidity(snapshot, scene).fresh});
  const finishing = observationEnded(snapshot) && snapshot.workerActive && !snapshot.commandPending;
  if (!action && !finishing) throw new Error('当前会话正在运行或已经实时连接，请等待状态更新。');
  if (action === 'reconnect' || finishing) {
    const sessionId = snapshot.sessionId;
    const fullyDisconnected = value => value?.sessionId === sessionId && closedObservation(value);
    if (!finishing) {
      try {
        snapshot = await request('live/disconnect', {observationOnly: true, sessionId});
      } catch (error) {
        let latest;
        try {latest = await request('live/state');} catch {throw error;}
        onSnapshot(latest);
        if (!fullyDisconnected(latest)) throw error;
        snapshot = latest;
      }
    }
    onSnapshot(snapshot);
    const deadline = now() + timeoutMs;
    while (true) {
      if (snapshot.sessionId !== sessionId || snapshot.flightActive || snapshot.controlAcquisitionPending || activeLivePhases.includes(snapshot.status) ||
          snapshot.commandPending && snapshot.commandPending !== 'disconnect') {
        throw new Error('会话状态已变化，已取消重新连接；未启动飞行。');
      }
      if (fullyDisconnected(snapshot)) break;
      if (now() >= deadline) throw Object.assign(new Error('旧观测会话尚未断开，请稍后重试。'), {waitingForSession: sessionId});
      await wait(150);
      snapshot = await request('live/state');
      onSnapshot(snapshot);
    }
  }
  return request('live/connect', connection);
}

if (typeof document !== 'undefined') initialize();

function initialize() {
  const $ = id => document.getElementById(id);
  const canvas = $('map'), ctx = canvas.getContext('2d');
  const colors = {visible: '#25a9b7', actual: '#09aa78', blocked: '#ebc45c', unknown: '#aeb8be', unviewed: '#f5efe4', outside: '#e7edf2', quality:'#b68bd4', route: '#7958a3'};
  const state = {
    scene: 'Scene1', scenes: [], result: null, id: null, layerIndex: 0, preferredHeight: 30,
    mode: 'ground', view: null, candidate: null, start: null, time: 0, playing: false,
    buildSequence: 0, viewSequence: 0, pendingView: null, viewTimer: null,
    width: 100, height: 100, scale: 1, center: [0, 0], background: null,
    assetSequence: 0, mapManifest: null, mapImages: new Map(), imageryInfo: null,
    workflowStep: 1, selectedLeg: null, selectedCandidateSegment:null,segmentSource:'final',groundVariant: 'elevation', obstacleVariant: 'elevation', opportunitySource:'all',
    rasterCache: new Map(), mapRequested: false, dirty: false, busy: false,
    live: null, liveBusy: false, livePollBusy: false, liveCameraBusy: false, previewWaitingForFlight: false,
    liveError: '', liveImageUrl: null, liveCameraSequence: 0, liveCameraStamp: NaN, livePollSequence: 0,
    liveBudgetEdited: false,
  };
  const modeInfo = {
    ground: ['G · 地面高程', '颜色表示地面高度。灰色的待确认格还缺少可靠的地面高度。'],
    obstacle: ['H · 障碍顶部高程', '建筑、树冠等上表面的 ENU 高程；地面分类未知不代表顶部高程未知。'],
    flyable: ['F · 当前高度可飞区域', '原生 F 图显示地图基础净空。场景航线还会预留障碍高度误差和横向跟踪间距。'],
    opportunity: ['全域可见机会', '按不同 P 的多朝向可见并集计数：0 / 1 / 2 / 3 / ≥4；不代表实际观测。'],
    currentView: ['当前虚拟视场', '蓝绿色为当前设置下的预测视野。启用遮挡判断时，黄色标记视场内被挡住的地面。'],
    route: ['预算内预期航线', '紫色编号表示计划观测点；拖动时间轴查看预期地面覆盖。'],
    live: ['实时观测 · 真实相机', '绿色已观测；黄色当前遮挡；蓝色上下层未确认；紫色GSD/入射角不足；灰色未知；浅色尚未观测。'],
  };
  const layer = () => state.result?.layers?.[state.layerIndex];
  const cells = () => state.result?.cells || [];
  const totalArea = () => numeric(state.result?.targetArea ?? state.result?.summary?.targetArea ?? state.result?.displayGrid?.targetArea, cells().reduce((sum, cell) => sum + numeric(cell.area), 0));
  const route = () => layer()?.route || {};
  const mapVariant = () => state.mode === 'ground' ? state.groundVariant : state.mode === 'obstacle' ? state.obstacleVariant : 'elevation';
  const fmt = (number, digits = 0) => new Intl.NumberFormat('zh-CN', {maximumFractionDigits: digits, minimumFractionDigits: digits}).format(numeric(number));
  const areaText = number => number >= 1e6 ? `${fmt(number / 1e6, 2)} km²` : `${fmt(number)} m²`;
  const percentage = (ids, denominator = totalArea()) => percentOf(areaOfIds(cells(), ids), denominator);

  const startingFlight = () => ['start', 'execute'].includes(state.liveCommand);
  const liveInputs = () => ({
    budget: $('liveBudget').value, speed: $('liveSpeed').value,
    clearance: $('liveClearance').value, maxAltitude: $('liveMaxAltitude').value,
  });
  const flightActive = () => Boolean(state.live?.flightActive || state.live?.controlAcquisitionPending || ['start', 'execute'].includes(state.live?.commandPending) ||
    state.live?.status !== 'connecting' && activeLivePhases.includes(state.live?.status));
  const liveValidity = () => {
    const validity = liveSnapshotValidity(state.live, state.scene);
    return state.liveError && !validity.historical ? {...validity, valid: false, fresh: false, poseFresh: false, sensorFresh: false, rgbFresh: false, sensorWithoutDepth: false, reason: state.liveError} : validity;
  };
  function clearLiveImage(message = '等待新的真实相机帧') {
    state.liveCameraSequence++;
    if (state.liveImageUrl) URL.revokeObjectURL(state.liveImageUrl);
    state.liveImageUrl = null; state.liveCameraStamp = NaN;
    $('liveImage').hidden = true; $('liveImage').removeAttribute('src');
    $('cameraPlaceholder').hidden = false; $('cameraPlaceholder').textContent = message;
    $('cameraStatus').textContent = message;
    $('cameraCaption').textContent = '';
  }
  function updateMapBadge() {
    if (state.mode === 'live') {
      const validity = liveValidity(), historical = validity.valid && validity.historical;
      $('mapBadge').textContent = historical ? '已结束 · 历史实测' : validity.frozen && validity.valid ? '降落前实测 · 已冻结' : validity.valid ? '实测图层 · 当前会话' : `实测图层 · ${validity.reason}`;
      const pose = historical ? state.live.evidence.vehiclePose || state.live.vehiclePose : state.live?.vehiclePose;
      $('heightBadge').textContent = validLivePose(pose) && (historical || validity.poseFresh) ? `${historical ? '末次观测' : '实际'} ENU Z ${fmt(pose.z, 1)} m` : '等待真实位姿';
      $('mapTitle').textContent = historical ? '历史实测 · 已结束' : validity.frozen ? '降落前实测' : modeInfo.live[0];
      $('mapDescription').textContent = validity.recorded ? '绿色和轨迹记录任务期间的实际观测。覆盖统计已冻结。' : modeInfo.live[1];
    } else {
      $('mapBadge').textContent = `预测图层 · ${layer()?.height ?? state.preferredHeight} m`;
      $('heightBadge').textContent = `${layer()?.height ?? state.preferredHeight} m · 预测`;
    }
  }
  function renderLive() {
    const live = state.live || {}, validity = liveValidity(), active = flightActive(), pending = state.liveBusy || Boolean(live.commandPending);
    const groundMessage = parkedGroundMessage(live, state.scene, $('liveClearance').value);
    const parkedSetup = prepareParkedStart(live, state.scene, $('liveClearance').value);
    const connectAction = liveConnectionAction(live, state.scene, {fresh: validity.fresh});
    const outsideScene = live.connected && live.scene === state.scene && live.insideScene === false;
    const setupHint = `${outsideScene ? '无人机在所选场景范围外。' : ''}点击校准并启动的按钮后，系统会核实接地、停桨和控制权，将模拟器中的无人机放到当前场景经校验的起点，再进行起飞检查。`;
    const labels = {disconnected: '未连接', connecting: '正在连接', preflight: '起飞前检查', planning: '保持位置 · 重规划中', readonly: '只读实时观测', running: '动态探索中', paused: '已暂停 · 保持位置', returning: '返航中', landing: '正在降落', complete: '探索已结束', error: '实时任务异常', landing_failed: '降落未确认', ownership_unconfirmed: '待核实 API 控制权'};
    labels.starting = '正在起飞';
    if (live.executionMode === 'saved-route') labels.running = '正在执行紫色航线';
    const interruption = interruptedRouteLabel(live);
    const historicalStatus = interruption ? `${interruption} · 历史实测` :
      (closedObservation(live) ? '已断开 · 历史实测' : '已结束 · 历史实测');
    const readableStatus = groundMessage ? (live.connected ? '起飞受限 · 只读观测' : '未起飞 · 会话已结束') :
      validity.valid && validity.historical ? historicalStatus : labels[live.status] || (live.connected ? '只读实时观测' : '未连接');
    $('liveStatus').textContent = `${readableStatus}${pending ? ' · 指令处理中' : ''}`;
    $('liveStatus').classList.toggle('stale', Boolean(live.connected && !validity.valid || state.liveError ||
      live.connectionError || live.error && !validity.historical));
    $('runtimeLabel').textContent = live.status === 'ownership_unconfirmed' ? `AirSim · ${readableStatus}` : active ? `AirSim ${live.flightActive ? '飞行中' : '执行准备'} · ${readableStatus}` : validity.valid && validity.historical ? historicalStatus : live.connected ? '只读实时观测' : '预测预览 · 未执行飞行';
    $('runtimeBadge').classList.toggle('flying', active);
    $('runtimeBadge').classList.toggle('stale', Boolean(live.connected && !validity.valid));
    $('liveSelection').textContent = `${fmt(activeRunSettings(live)?.budget ?? $('liveBudget').value)} s · ${fmt(layer()?.height ?? state.preferredHeight)} m`;
    $('liveConnect').textContent = connectAction === 'reconnect' ? '重新连接 · 实时观测' : '连接 · 只读观测';
    $('liveConnect').disabled = !state.id || state.busy || pending || active || !connectAction;
    const freshSetup = parkedSetup && validity.sensorWithoutDepth &&
      (!live.evidence?.sessionId || live.evidence.sessionId === live.sessionId);
    $('liveStart').disabled = pending || active || !state.id || state.busy || Boolean(state.liveError) ||
      observationTimedOut(live) || (!validity.valid && !freshSetup) || validity.historical || outsideScene ||
      Boolean(groundMessage && !parkedSetup) || live.controllerAvailable === false || live.externalControllerActive === true;
    $('liveStart').textContent = parkedSetup ? '校准起点并启动动态探索' : '启动动态探索';
    $('liveStart').title = parkedSetup ? setupHint : groundMessage || (outsideScene ? '启动动态探索需要无人机已位于所选场景内。' : '');
    let executionError = '';
    try { savedRouteExecutionSettings({id: state.id, result: state.result, layerIndex: state.layerIndex, scene: state.scene, live, settings: liveInputs(), pollError: state.liveError}); }
    catch (error) { executionError = error.message; }
    $('liveExecute').disabled = pending || active || state.busy || Boolean(executionError);
    $('liveExecute').textContent = outsideScene || parkedSetup ? '校准起点并执行紫线' : '执行当前紫色航线';
    $('liveExecute').title = executionError || (outsideScene || parkedSetup ? setupHint : '执行此预评估记录的所选航线，实飞前校验并重新核算时间。');
    const execution = live.routeExecution || live.plan?.routeExecution || live.plan?.route?.routeExecution;
    const selectedIdentity = state.id && layer() ? `${state.scene} · ${layer().height} m · 记录 ${state.id}` : '等待选择预测航线';
    const pinned = execution?.sourceId && live.scene === state.scene;
    $('routeExecutionSource').textContent = pinned ? `执行来源：${execution.sourceId} · 第 ${Number(execution.sourceLayer) + 1} 层${execution.sourceHash ? ` · 校验 ${String(execution.sourceHash).slice(0, 12)}` : ''}${execution.sourceId !== state.id || Number(execution.sourceLayer) !== state.layerIndex ? '；与当前预览不同' : ' · 对应当前紫色航线'}` : `当前紫色航线：${selectedIdentity}`;
    $('routeExecutionEstimate').textContent = pinned ? `${Number.isFinite(execution.estimatedDuration) ? `实飞预计 ${fmt(execution.estimatedDuration, 1)} s；` : ''}${Number.isFinite(execution.requiredBudget) ? `所需预算至少 ${fmt(execution.requiredBudget, 1)} s；` : ''}${Number.isFinite(execution.completedFrames) && Number.isFinite(execution.totalFrames) ? `进度 ${execution.completedFrames} / ${execution.totalFrames}；` : ''}原航线顺序保留；可在上方“实际执行预算”选择 30 分钟或输入秒数。` : '上方“实际执行预算”单独设置飞行时限，保留当前紫色航线。起飞前核算接入与返航；预算不足时不会启动。';
    $('livePause').disabled = pending || !active || !['running', 'planning'].includes(live.status);
    $('liveResume').disabled = pending || !active || live.status !== 'paused';
    const stopControl = liveStopControl(live, state.liveCommand);
    $('liveStop').textContent = stopControl.label;
    $('liveStop').disabled = stopControl.disabled;
    $('liveDisconnect').disabled = pending || active || !live.connected;
    for (const id of ['liveVehicle', 'liveCamera', 'livePort']) $(id).disabled = Boolean(live.connected) || pending || active;
    for (const id of ['liveBudget', 'liveSpeed', 'liveClearance', 'liveMaxAltitude']) $(id).disabled = pending || active;
    document.querySelectorAll('[data-live-budget]').forEach(button => {
      button.disabled = pending || active;
      button.setAttribute('aria-pressed', String(Number(button.dataset.liveBudget) === Number($('liveBudget').value)));
    });
    $('scene').disabled = active || startingFlight();
    $('build').disabled = state.busy || active || startingFlight();
    $('build').title = active || startingFlight() ? '当前飞行会话正在执行指令，待任务结束并释放控制权后可重新计算预测。' : '使用已保存的场景地图计算离线预测';
    $('setStart').disabled = !state.candidate || state.busy || active || startingFlight();
    $('budget').disabled = active || startingFlight();
    $('cameraOcclusion').disabled = state.busy || active || startingFlight();
    document.querySelectorAll('[data-height]').forEach(button => { button.disabled = active || startingFlight() || Boolean(state.result && !state.result.layers.some(entry => Number(entry.height) === Number(button.dataset.height))); });
    const coverage = validity.valid ? actualGroundCoverage(live) : null;
    $('actualMetric').innerHTML = `${coverage == null ? '—' : fmt(coverage, 1)}<small>%</small>`;
    $('actualTag').textContent = validity.valid ? validity.historical ? '历史实测' : validity.frozen ? '降落前实测' : '真实观测' : live.connected ? '待更新' : '未连接';
    $('actualDetail').textContent = coverage == null ? validity.reason : `${areaText(live.evidence.metrics.coveredArea)} / ${areaText(live.evidence.metrics.targetArea)} 候选地面（含几何未知）`;
    $('liveClock').textContent = live.budget != null ? `${fmt(live.elapsed, 1)} / ${fmt(live.budget)} s · ${readableStatus}` : '—';
    const pose = validity.valid && validity.historical ? live.evidence.vehiclePose || live.vehiclePose : validity.poseFresh ? live.vehiclePose : null;
    $('livePose').textContent = pose ? `${validity.historical ? '末次观测 ' : ''}E ${fmt(pose.x, 1)} · N ${fmt(pose.y, 1)} · U ${fmt(pose.z, 1)} m` : '等待有效真实位姿';
    const camera = live.cameraSettings || {}, cameraPose = validity.historical ? live.evidence?.cameraPose || live.cameraPose : live.cameraPose;
    $('liveCameraInfo').textContent = (validity.poseFresh || validity.historical) && validity.matchesScene && camera.hfov != null ? `${validity.historical ? '记录参数 ' : ''}HFOV ${fmt(camera.hfov, 1)}° · ${fmt(camera.width)} × ${fmt(camera.height)}${validLivePose(cameraPose) ? ` · Z ${fmt(cameraPose.z, 1)} m` : ''}` : '等待真实相机参数';
    const stamp = validity.sensorWithoutDepth ? validity.sensorStamp : validity.stamp;
    $('liveStamp').textContent = Number.isFinite(stamp) ? `${new Date(stamp).toLocaleTimeString('zh-CN')} · ${validity.historical ? '历史记录' : validity.frozen ? '末次任务观测 · 已冻结' : validity.sensorWithoutDepth ? '相机已更新，深度无效' : validity.fresh ? '当前' : '已过期'} · 计划 v${fmt(live.planRevision)}` : '等待首帧';
    $('liveHeightNote').textContent = `实测使用真实相机位姿${validLivePose(cameraPose) && validity.poseFresh ? `（ENU 高度 ${fmt(cameraPose.z, 1)} m）` : ''}；当前预测参考 ${fmt(layer()?.height ?? state.preferredHeight)} m。分母为原生候选地面（含几何未知）${validity.valid && Number.isFinite(live.evidence.metrics.knownGroundArea) ? `，其中已知几何 ${areaText(live.evidence.metrics.knownGroundArea)}` : ''}；树下等未建模地面仍需验证。`;
    const submitting = startingFlight() || ['start', 'execute'].includes(live.commandPending);
    const rawError = state.liveCommandError || (state.liveCommand === 'reconnect' || submitting ? '' : live.error || live.connectionError) || '';
    const outsideError = rawError.includes('Actual vehicle position is outside the selected Scene ROI');
    const timedOut = !state.liveCommandError && !!rawError && observationTimedOut(live);
    const budgetNotice = rawError && !state.liveCommandError && savedRouteBudgetNotice(live, {
      id: state.id, scene: state.scene, layerIndex: state.layerIndex, settings: liveInputs(),
    });
    const timeoutMessage = timedOut ? 'AirSim 观测请求超时。' + (connectAction === 'reconnect' ? '点击“重新连接 · 实时观测”重新读取相机和位姿。' : '等待观测会话恢复连接。') + '离线预测仍可使用。' : '';
    const errorText = outsideError ? `起飞前检查未通过，无人机位于 ${live.scene || state.scene} 范围外。` : state.liveCommandError || timeoutMessage || budgetNotice || groundMessage || rawError;
    $('liveMessage').classList.toggle('task-error', Boolean(state.liveCommandError || live.connectionError ||
      groundMessage || rawError && !validity.historical));
    $('liveErrorDetails').hidden = !outsideError && !timedOut;
    $('liveRawError').textContent = outsideError || timedOut ? rawError : '';
    const landingMessage = liveLandingMessage(live);
    let message = landingMessage && validity.historical ? state.liveCommandError || landingMessage :
      landingMessage ? [state.liveCommandError, landingMessage].filter(Boolean).join(' ') : errorText;
    if (parkedSetup && message === groundMessage) message += setupHint;
    if (outsideError && outsideScene && !pending && !active && !executionError) {
      message += '点击“校准起点并执行紫线”可从该场景的公共起点重新执行。';
    }
    if (!message) {
      if (state.liveCommand === 'reconnect') message = '正在断开旧观测并重新连接真实相机。';
      else if (validity.valid && validity.historical) message = '本次任务已结束，当前显示历史实测。点击“重新连接 · 实时观测”可恢复当前相机。';
      else if (live.externalControllerActive) message = '无人机正由其他任务控制。本页继续显示相机和观测地图。';
      else if (validity.sensorWithoutDepth && outsideScene && !executionError && !pending && !active) message = `${validity.reason}。${setupHint}`;
      else if (live.reason) message = live.reason;
      else if (pending) message = '指令已提交，等待服务器确认状态。';
      else if (!live.connected) message = '点击“连接 · 只读观测”读取当前相机。';
      else if (validity.sensorWithoutDepth) message = `${validity.reason}。等待场景内有效深度观测。`;
      else if (!validity.valid) message = connectAction === 'reconnect' && !active ? `${validity.reason}。可点击“重新连接 · 实时观测”恢复观测。` : validity.reason;
      else message = outsideScene ? setupHint : '真实相机帧正在更新。';
    }
    $('liveMessage').textContent = message;
    if (!validity.valid) state.rasterCache.delete('live');
    if (validity.historical) clearLiveImage('已结束 · 历史实测，不显示实时画面');
    else if (!validity.rgbFresh) {
      const cameraMessage = Number.isFinite(validity.rgbStamp) && Date.now() - validity.rgbStamp > 6000
        ? '相机画面已过期，等待新帧' : '等待新的相机画面';
      clearLiveImage(state.liveError || (live.connected && validity.matchesScene ? cameraMessage : validity.reason));
    }
    else if (state.liveImageUrl && Date.now() - state.liveCameraStamp > 6000) clearLiveImage('相机画面已过期，等待新帧');
    updateMapBadge();
    if (state.mode === 'live') { updateLegend(); requestDraw(); }
  }
  function acceptLive(snapshot) {
    const next = snapshot?.state || snapshot;
    if (!next || typeof next !== 'object') throw new Error('实时状态响应无效');
    const newSession = next.sessionId !== state.live?.sessionId;
    if (state.waitingForSession && (next.sessionId !== state.waitingForSession || closedObservation(next))) {
      state.liveCommandError = '';
      state.waitingForSession = null;
    }
    if (newSession || next.scene !== state.live?.scene || !next.connected) clearLiveImage();
    state.live = next; state.liveError = ''; state.rasterCache.delete('live');
    if (state.previewWaitingForFlight && !flightActive() && !startingFlight()) {
      state.previewWaitingForFlight = false;
      const message = '可点击“重新计算预测”生成离线预测。';
      status(message, 0); $('settingsNote').textContent = message;
      if (!state.result) $('emptyDescription').textContent = message;
    }
    const settingsRun = `${next.sessionId || ''}:${next.runId || ''}`;
    const settings = activeRunSettings(next);
    if (settings && state.liveSettingsRun !== settingsRun) {
      for (const [field, key] of [['liveBudget', 'budget'], ['liveSpeed', 'speed'], ['liveClearance', 'clearance'], ['liveMaxAltitude', 'maxAltitude']]) {
        if (Number.isFinite(settings[key])) $(field).value = settings[key];
      }
      state.liveSettingsRun = settingsRun;
    }
    // Following an existing session changes this page's view only, never the simulator scene.
    const followSession = flightActive() || newSession && (next.connected || liveSnapshotValidity(next, next.scene).historical);
    if (followSession && /^Scene[1-6]$/.test(next.scene) && next.scene !== state.scene) {
      state.scene = next.scene; $('scene').value = next.scene; loadScene(true);
    }
    if (newSession && followSession) setMode('live');
    renderLive();
  }
  async function pollLive() {
    if (state.livePollBusy || state.liveBusy) return;
    state.livePollBusy = true;
    const sequence = state.livePollSequence;
    try {
      const snapshot = await api(liveStatePath(), undefined, {cache: 'no-store', signal: AbortSignal.timeout(5000)});
      if (sequence === state.livePollSequence) acceptLive(snapshot);
    }
    catch (error) { if (sequence === state.livePollSequence) { state.liveError = `实时状态不可用：${error.message}`; state.rasterCache.delete('live'); renderLive(); } }
    finally { state.livePollBusy = false; }
  }
  function liveStatePath() {
    return `live/state?clearance=${liveStartSettings(liveInputs()).clearance}`;
  }
  async function liveCommand(command, data = {}) {
    if (state.liveBusy && command !== 'stop') return;
    state.liveBusy = true; state.liveCommand = command; state.liveCommandError = ''; state.waitingForSession = null;
    state.livePollSequence++;
    if (command === 'connect') { state.live = null; state.liveError = ''; state.rasterCache.delete('live'); clearLiveImage(); }
    renderLive();
    try {
      const result = command === 'reconnect' ? await reconnectLiveObservation({
        request: (path, payload) => api(path === 'live/state' ? liveStatePath() : path, payload, {signal: AbortSignal.timeout(6000)}),
        payload: data, scene: state.scene, onSnapshot: acceptLive,
      }) : await api(`live/${command}`, data);
      acceptLive(result);
      if (['connect', 'reconnect', 'start', 'execute'].includes(command)) setMode('live');
    } catch (error) {
      state.waitingForSession = error.waitingForSession || null;
      state.liveCommandError = `${({connect: '连接', reconnect: '重新连接', start: '启动', execute: '执行紫色航线', pause: '暂停', resume: '继续', stop: liveStopControl(state.live).label, disconnect: '断开'})[command]}失败：${error.message}`;
      toast(state.liveCommandError);
    } finally { state.liveBusy = false; state.liveCommand = null; renderLive(); }
  }
  async function pollLiveCamera() {
    const validity = liveValidity();
    if (state.liveCameraBusy || !validity.rgbFresh) return;
    state.liveCameraBusy = true;
    const sessionId = state.live.sessionId, sequence = ++state.liveCameraSequence;
    try {
      const response = await fetch(`/api/prediction/live/camera?sessionId=${encodeURIComponent(sessionId || '')}&t=${Date.now()}`, {cache: 'no-store', signal: AbortSignal.timeout(5000)});
      if (!response.ok || !response.headers.get('content-type')?.startsWith('image/')) throw new Error('暂无可用相机帧');
      const imageSession = response.headers.get('X-Session-Id');
      const imageStamp = observationTimestamp({timestamp: response.headers.get('X-Observation-Timestamp')});
      if (imageSession !== sessionId) throw new Error('相机会话已变化，等待新状态');
      if (!Number.isFinite(imageStamp) || Date.now() - imageStamp > 6000 || imageStamp - Date.now() > 2000) throw new Error('相机帧已过期，等待新帧');
      const blob = await response.blob();
      if (sequence !== state.liveCameraSequence || state.live?.sessionId !== sessionId || !liveValidity().rgbFresh) return;
      const previous = state.liveImageUrl; state.liveImageUrl = URL.createObjectURL(blob); state.liveCameraStamp = imageStamp;
      $('liveImage').src = state.liveImageUrl; $('liveImage').hidden = false; $('cameraPlaceholder').hidden = true;
      $('cameraStatus').textContent = '真实画面';
      $('cameraCaption').textContent = `会话相机 · 帧时间 ${new Date(imageStamp).toLocaleTimeString('zh-CN')} · 独立于预测预演`;
      if (previous) URL.revokeObjectURL(previous);
    } catch (error) { if (sequence === state.liveCameraSequence) clearLiveImage(error.message); }
    finally { state.liveCameraBusy = false; }
  }

  async function api(path, data, options = {}) {
    const response = await fetch(`/api/prediction/${path}`, {
      ...options, headers: data ? {'Content-Type': 'application/json'} : {},
      ...(data ? {method: 'POST', body: JSON.stringify(data)} : {}),
    });
    let result;
    try { result = await response.json(); } catch { throw new Error(`服务响应异常（${response.status}）`); }
    if (!response.ok) throw Object.assign(new Error(result.error || result.detail || `请求失败（${response.status}）`), {code: result.code});
    return result;
  }
  function toast(message) {
    $('toast').textContent = message; $('toast').hidden = false;
    clearTimeout(toast.timer); toast.timer = setTimeout(() => { $('toast').hidden = true; }, 5200);
  }
  function status(message, fraction = 0, error = false) {
    $('statusText').textContent = message;
    $('progressBar').style.width = `${clamp(fraction, 0, 1) * 100}%`;
    $('jobStatus').classList.toggle('error', error);
  }
  function readSettings() {
    const settings = {scene: state.scene, heights: [20, 30, 50], budget: predictionBudgetSeconds($('budget').value),
      cameraOcclusion: $('cameraOcclusion').value === 'on'};
    for (const key of ['hfov', 'maxRange', 'spacing', 'cellSize', 'speed', 'clearance']) {
      const input = $(key);
      settings[key] = clamp(numeric(input.value, input.defaultValue), numeric(input.min), numeric(input.max));
      input.value = settings[key];
    }
    if (state.start) settings.start = [state.start.x, state.start.y];
    return settings;
  }
  function setBusy(busy) {
    state.busy = busy; $('build').disabled = busy;
    $('build').textContent = busy ? '正在计算预测…' : '↻ 重新计算预测';
    $('setStart').disabled = busy || !state.candidate;
    renderLive();
  }
  function nativeOverlay() {
    if (state.result?.scene !== state.scene) return null;
    const name = nativeMapLayer(state.mapManifest, state.result, state.mode, layer()?.height, mapVariant());
    return name && state.mapImages.get(name) || null;
  }
  function renderWorkflow() {
    const step = state.workflowStep, definition = workflowSteps[step-1];
    const data = workflowSnapshot({result:state.result,layerIndex:state.layerIndex,manifest:state.mapManifest,view:state.view,live:state.live,step,opportunitySource:state.opportunitySource,segmentSource:state.segmentSource});
    $('workflowTitle').textContent = `${String(step).padStart(2,'0')} · ${definition[0]}`;
    $('workflowExplanation').textContent = definition[2]; $('workflowSource').textContent = data.source;
    $('workflowStatus').textContent = !state.result ? '等待预测' : data.ready ? '当前步骤数据已就绪' : step === 10 ? '等待有效实测' : '当前步骤明细尚未生成';
    document.querySelectorAll('[data-step]').forEach(button => button.setAttribute('aria-pressed',String(Number(button.dataset.step)===step)));
    $('workflowFacts').replaceChildren();
    for (const [label,value,unit] of data.fields) {
      const item=document.createElement('div'), strong=document.createElement('strong'); item.textContent=label;
      strong.textContent=(value==null?'—':typeof value==='number'?fmt(value,Number.isInteger(value)?0:2):String(value))+(value!=null&&unit?' '+unit:''); item.append(strong); $('workflowFacts').append(item);
    }
    const explanations = {'new-complementary-area':'增加互补覆盖','redundant-after-selected-union':'已选并集内重复','unreachable-from-start':'起点不可达','no-visible-ground':'无已知地面可见','new-visible-ground':'增加新的可见地面','extra-scarce-opportunity':'增加稀缺区域观察机会','no-new-or-scarce-coverage':'没有新增或稀缺区域收益','maxGsdMetersPerPixel':'最大地面像素尺寸 / m·px⁻¹','minIncidenceCosine':'最小入射余弦','maxRangeMeters':'最大距离 / m','depthToleranceMeters':'深度容差 / m','subcellSamples':'每格位置采样数','neighboursPerSample':'每个采样的邻接深度像素数','referenceSurface':'参考表面'};
    $('workflowTable').replaceChildren();
    if (data.columns.length) {
      const table=document.createElement('table'),head=document.createElement('thead'),hr=document.createElement('tr'),body=document.createElement('tbody');
      data.columns.forEach(text=>{const th=document.createElement('th');th.textContent=text;hr.append(th);});head.append(hr);table.append(head,body);
      for (const row of data.rows) {
        const tr=document.createElement('tr');
        row.values.forEach(value=>{const td=document.createElement('td');td.textContent=value==null?'—':typeof value==='number'?fmt(value,Number.isInteger(value)?0:2):explanations[value]||String(value);tr.append(td);});
        if (row.leg!=null) {
          tr.dataset.leg=row.leg;tr.tabIndex=0;tr.classList.toggle('selected',row.leg===state.selectedLeg);tr.setAttribute('aria-label',`查看航段 ${row.leg+1}`);
          tr.onclick=()=>{state.selectedLeg=row.leg;state.time=numeric(route().legs[row.leg].endTime);$('timeline').value=state.time;setMode('route');updateTimeline();};
        } else if(row.candidateSegment!=null){
          tr.dataset.leg=row.candidateSegment;tr.tabIndex=0;tr.classList.toggle('selected',row.candidateSegment===state.selectedCandidateSegment);tr.setAttribute('aria-label',`查看候选航段 ${row.candidateSegment+1}`);
          tr.onclick=()=>{state.selectedCandidateSegment=row.candidateSegment;state.selectedLeg=null;setMode('route');};
        } else if (row.candidate!=null) {
          tr.dataset.candidate=row.candidate;tr.tabIndex=0;tr.setAttribute('aria-label',`查看候选 P ${row.candidate}`);
          tr.onclick=()=>{const candidate=layer()?.candidates?.find(c=>c.id===row.candidate);if(candidate) selectCandidate(candidate);};
        }
        tr.onkeydown=event=>{if(tr.onclick&&(event.key==='Enter'||event.key===' ')){event.preventDefault();tr.onclick();}};
        body.append(tr);
      }
      if (!data.rows.length) {const tr=document.createElement('tr'),td=document.createElement('td');td.colSpan=data.columns.length;td.textContent=data.ready?'本次没有产生该类记录':'当前记录缺少该步骤明细';td.className='table-empty';tr.append(td);body.append(tr);}
      $('workflowTable').append(table);
    }
    $('workflowNote').textContent=data.note;
  }
  function renderVariants() {
    const variants = state.mode === 'ground' ? [['elevation','地面 ENU 高程'],['domain','候选地面分类']] : state.mode === 'obstacle' ? [['elevation','顶部 ENU 高程'],['relative','相对地面高度']] : [];
    if(state.mode==='ground' && state.mapManifest?.rasters?.GReview)variants.push(['review','本次地面校验']);
    if(state.groundVariant==='review' && !state.mapManifest?.rasters?.GReview)state.groundVariant='elevation';
    $('mapVariantLabel').hidden=!variants.length;$('opportunitySourceLabel').hidden=state.mode!=='opportunity';
    $('segmentSourceLabel').hidden=state.workflowStep!==8;
    $('mapVariant').replaceChildren(...variants.map(([value,text])=>Object.assign(document.createElement('option'),{value,textContent:text,selected:value===mapVariant()})));
    if(state.mode==='ground'&&mapVariant()==='review'){$('mapTitle').textContent='G · 本次地面校验';$('mapDescription').textContent='绿色是本次新确认的地面。黄色只测到了上方表面。紫色有高度记录，灰色缺少可核对的记录，这两类都还不能确认是地面。';}
    else if(state.mode==='ground'&&mapVariant()==='domain'){$('mapTitle').textContent='G · 候选地面分类';$('mapDescription').textContent='蓝色是地图已经确认的地面。灰色表示还不知道这里是不是地面。棕色在候选范围外。';}
    else if(state.mode==='ground'&&state.mapManifest?.rasters?.G?.numericKey==='GConfirmed'){$('mapTitle').textContent=modeInfo.ground[0];$('mapDescription').textContent='下载地图后，读取 GConfirmed 可查看已确认的地面高度。待确认和候选范围外的格子留空（NaN）。';}
    else if(state.mode==='obstacle'&&mapVariant()==='relative'){$('mapTitle').textContent='H · 相对地面高度';$('mapDescription').textContent='已知顶部高程减去同列已知地面高程；缺少任一项时保留未知。';}
    else if(['ground','obstacle'].includes(state.mode)){$('mapTitle').textContent=modeInfo[state.mode][0];$('mapDescription').textContent=modeInfo[state.mode][1];}
  }
  const detailImages = new Map();
  function renderMapAssets() {
    const info = state.imageryInfo, manifest = state.mapManifest;
    const hd = info?.detail;
    const imagery = hd ? `实采超清影像 2.5 cm/像素 · ${fmt(hd.width)} × ${fmt(hd.height)} · 有效像素 ${fmt(hd.validFraction*100,1)}%` : info?.synthetic ? '示意底图' : info?.resolution > 0 ? `影像 ${fmt(info.resolution, 2)} m/像素 · ${fmt(info.width)} × ${fmt(info.height)}` : '影像分辨率待确认';
    const geometry = manifest?.resolution > 0 ? `几何 ${fmt(manifest.resolution, 2)} m/格` : '原生几何待加载';
    const compatible = !!nativeMapLayer(manifest, state.result, 'ground', layer()?.height);
    const activeNative = !!nativeOverlay();
    let detail = !manifest ? '原生三图暂不可用，使用采样显示' : !state.result ? '等待预测结果校验配准' : !compatible ? '预测与原生几何版本不一致，使用采样显示' : '原生 G / H / F 已就绪';
    if (compatible && ['ground', 'obstacle', 'flyable'].includes(state.mode)) {
      detail = activeNative ? '当前显示原生几何图' : state.mode === 'flyable' ? '当前采样图显示计入执行余量后的航线可用空域' : '原生图加载中，暂用采样显示';
    }
    const review=info?.groundReview;
    $('mapAssetInfo').textContent = `${imagery} · ${geometry} · ${detail}`+(review?` · 本次复核 ${fmt(review.checked)} m²，新增确认地面 ${fmt(review.confirmed)} m²，待证 ${fmt(review.pending)} m²`:'');
    $('mapAssetInfo').title = '影像像素与几何栅格分别计量；影像变清晰不会提高地形测量精度或实测覆盖率。';
    const imageLink = $('downloadImagery'), dataLink = $('downloadMaps'), layerLink = $('downloadMapLayer');
    imageLink.hidden = !info || info.synthetic === true;
    imageLink.href = `/api/prediction/${hd?'detail-image':'background'}?scene=${encodeURIComponent(state.scene)}`;
    imageLink.download = `${state.scene}-${hd?'2.5cm':'imagery'}.png`;
    dataLink.hidden = !manifest;
    dataLink.href = `/api/prediction/map-data?scene=${encodeURIComponent(state.scene)}`;
    dataLink.download = `${state.scene}-G-H-F.npz`;
    const name = nativeMapLayer(manifest, state.result, state.mode, layer()?.height, mapVariant());
    layerLink.hidden = !name;
    if (name) { layerLink.href = `/api/prediction/map-layer?scene=${encodeURIComponent(state.scene)}&layer=${encodeURIComponent(name)}`; layerLink.download = `${state.scene}-${name}.png`; layerLink.textContent = `下载 ${name} 图`; }
    renderVariants(); renderWorkflow();
  }
  async function loadMapAssets(scene) {
    const sequence = ++state.assetSequence;
    const current = () => state.assetSequence === sequence && state.scene === scene;
    state.background = null; state.mapManifest = null; state.imageryInfo = null; state.mapImages.clear(); detailImages.clear();
    renderMapAssets();
    const image = new Image();
    image.onload = () => { if (current()) { state.background = image; requestDraw(); } };
    image.onerror = () => { if (current()) requestDraw(); };
    image.src = `/api/prediction/background?scene=${encodeURIComponent(scene)}`;
    await Promise.allSettled([
      api(`background-info?scene=${encodeURIComponent(scene)}`).then(info => {
        if (!current() || info.scene !== scene) return;
        state.imageryInfo = info; renderMapAssets(); requestDraw();
      }),
      api(`maps?scene=${encodeURIComponent(scene)}`).then(manifest => {
        if (!current() || manifest.scene !== scene || manifest.status !== 'complete') return;
        state.mapManifest = manifest; renderMapAssets();
        for (const name of ['G', 'G-domain', ...(manifest.rasters?.GReview?['G-review']:[]), 'H', 'H-relative', 'F-20m', 'F-30m', 'F-50m']) {
          const overlay = new Image();
          overlay.onload = () => {
            if (!current() || overlay.naturalWidth !== manifest.width || overlay.naturalHeight !== manifest.height) return;
            state.mapImages.set(name, overlay); renderMapAssets(); updateLegend(); requestDraw();
          };
          overlay.src = `/api/prediction/map-layer?scene=${encodeURIComponent(scene)}&layer=${name}&v=${encodeURIComponent(manifest.files?.[`${name}.png`]?.sha256 || manifest.geometryFingerprint)}`;
        }
      }),
    ]);
  }
  async function loadScene(followActiveSession = false) {
    if (!followActiveSession && (flightActive() || startingFlight())) return;
    const sequence = ++state.buildSequence;
    state.previewWaitingForFlight = false;
    stopPlayback(); state.result = null; state.id = null; state.candidate = null; state.view = null; state.start = null;
    state.viewSequence++; state.rasterCache.clear();
    $('emptyState').hidden = false; $('emptyTitle').textContent = '正在建立全域预评估';
    $('emptyDescription').textContent = '加载地面、障碍与候选视点。计算完成后可比较三个高度。';
    $('sceneTitle').replaceChildren(document.createTextNode(state.scene), Object.assign(document.createElement('span'), {textContent: '／ 全域预测'}));
    $('startNote').textContent = '规划起点：自动选择安全候选点。';
    $('export').disabled = true; $('showView').disabled = true; $('setStart').disabled = true;
    $('yaw').disabled = true; $('pitch').disabled = true;
    $('potentialMetric').innerHTML = '—<small>%</small>'; $('routeMetric').innerHTML = '—<small>%</small>'; $('durationMetric').innerHTML = '—<small>s</small>';
    $('potentialDetail').textContent = '采样视点的可见并集，非可观测上限'; $('routeDetail').textContent = '等待预算航线'; $('durationDetail').textContent = '包含返程段';
    $('potentialMeter').style.width = '0%'; $('routeMeter').style.width = '0%';
    $('scopeArea').textContent = ''; $('routeStopNote').hidden = true;
    $('comparisonRows').innerHTML = '<tr><td colspan="5" class="table-empty">预测完成后显示高度对比</td></tr>';
    $('timeline').disabled = true; $('play').disabled = true; $('timeline').value = 0; $('timeLabel').textContent = '0 / 0 s'; $('scrubCoverage').textContent = '预期覆盖 0% · 预测预演';
    state.rasterCache.delete('live'); clearLiveImage(); renderLive();
    renderPose();
    setBusy(true); status('检查已保存的场景预测…', .02);
    loadMapAssets(state.scene); requestDraw();
    try {
      let latest = await api(`latest?scene=${encodeURIComponent(state.scene)}`);
      latest = latest?.job || latest;
      if (sequence !== state.buildSequence) return;
      if (latest?.result?.layers) { acceptResult(latest.result, latest.id || latest.result.id, latest); return; }
      if (latest?.layers) { acceptResult(latest, latest.id); return; }
      if (latest?.id && latest.status !== 'error') { await poll(latest.id, sequence); return; }
    } catch { /* A scene with no saved job is computed automatically once. */ }
    if (sequence === state.buildSequence) await build();
  }
  async function build() {
    if (flightActive() || startingFlight()) {
      setBusy(false);
      showPreviewFlightBlock();
      return;
    }
    const sequence = ++state.buildSequence;
    state.previewWaitingForFlight = false;
    const settings = readSettings();
    stopPlayback(); setBusy(true); state.dirty = false;
    status('准备地面、障碍与三个高度的候选视点…', .02);
    $('settingsNote').textContent = '正在计算三个高度；完成前保留上一份结果。';
    try {
      const job = await api('build', settings);
      if (sequence !== state.buildSequence) return;
      if (job.result?.layers) acceptResult(job.result, job.id);
      else if (job.layers) acceptResult(job, job.id);
      else if (job.id) await poll(job.id, sequence);
      else throw new Error('未收到有效的预测任务编号');
    } catch (error) {
      if (sequence !== state.buildSequence) return;
      if (error.code === 'flight_busy') {
        setBusy(false);
        showPreviewFlightBlock();
        return;
      }
      setBusy(false); status(`预测未完成：${error.message}`, 0, true);
      $('settingsNote').textContent = '可调整参数后重新计算；尚未产生新的预测。';
      if (!state.result) { $('emptyTitle').textContent = '暂时无法完成预测'; $('emptyDescription').textContent = `${error.message}。可点击“重新计算预测”重试。`; }
      toast(error.message);
    }
  }
  function showPreviewFlightBlock() {
    state.previewWaitingForFlight = true;
    const message = '飞行会话正在执行指令。任务结束并释放控制权后，可重新计算离线预测。';
    status(message, 0); $('settingsNote').textContent = message;
    if (!state.result) { $('emptyTitle').textContent = '等待计算预测'; $('emptyDescription').textContent = message; }
  }
  async function poll(id, sequence) {
    while (sequence === state.buildSequence) {
      const job = await api(`jobs/${encodeURIComponent(id)}`);
      if (sequence !== state.buildSequence) return;
      if (job.status === 'error' || job.status === 'failed') throw new Error(job.error || '预测任务失败');
      if (job.result?.layers && ['complete', 'completed', 'done'].includes(job.status)) { acceptResult(job.result, job.id || id); return; }
      const progress = job.progress || {};
      status(progress.message || '正在评估候选视点与预算航线…', numeric(progress.fraction, .08));
      $('emptyDescription').textContent = progress.message || '正在计算几何可见性；首次计算需要稍等片刻。';
      await new Promise(resolve => setTimeout(resolve, 1000));
    }
  }
  function acceptResult(result, id, metadata = {}) {
    if (!Array.isArray(result.layers) || !result.layers.length) throw new Error('预测结果没有可展示的高度图层');
    state.result = result; state.id = id || result.id; state.rasterCache.clear();
    state.layerIndex = Math.max(0, result.layers.findIndex(entry => Number(entry.height) === state.preferredHeight));
    state.dirty = false; setBusy(false); $('emptyState').hidden = true; $('export').disabled = false;
    $('heightHint').textContent = result.layers.length === 3 ? '已计算三个高度；切换高度无需重新计算。' : `当前保存结果包含 ${fmt(result.layers.length)} 个高度；重新计算可比较 20 / 30 / 50 m。`;
    const settings = result.options || result.parameters || result.settings || result.config || {};
    $('cameraOcclusion').value = settings.cameraOcclusion === false ? 'off' : 'on';
    if (settings.budget !== undefined) {
      const seconds = predictionBudgetSeconds(settings.budget);
      const value = seconds === null ? 'unlimited' : String(seconds);
      if (![...$('budget').options].some(option => option.value === value)) {
        $('budget').append(Object.assign(document.createElement('option'), {value, textContent: `自定义 · ${predictionBudgetText(seconds)}`}));
      }
      $('budget').value = value;
      if (!state.liveBudgetEdited && !flightActive() && !startingFlight() && seconds !== null && seconds <= 1800) {
        $('liveBudget').value = clamp(seconds, 60, 1800);
      }
    }
    for (const key of ['hfov', 'maxRange', 'spacing', 'cellSize', 'speed', 'clearance']) if (settings[key] != null) $(key).value = settings[key];
    $('settingsNote').textContent = '预测已就绪。修改参数后点击重新计算。';
    status(metadata.historicalPreview ? '已载入历史预测 · 可重新计算更新' : '预测已完成 · 未执行飞行', 1);
    if (metadata.historicalPreview) $('settingsNote').textContent = '当前为已保存的历史预测；可重新计算刷新本次评估。';
    $('samplingNote').textContent = `计算范围：${result.world?.name || state.scene} · 候选地面 ${areaText(totalArea())} · ${fmt(cells().length)} 个评估单元 · 有效网格 ${fmt(result.effectiveCellSize ?? settings.cellSize, 1)} m · 有效视点间距 ${fmt(layer()?.effectiveSpacing ?? settings.spacing, 1)} m。各高度分别规划，不含高度间转移。`;
    const regionArea = result.regionArea ?? result.roiArea;
    $('scopeArea').textContent = regionArea != null ? ` 场景 ${areaText(regionArea)} · 候选地面 ${areaText(totalArea())}${result.excludedArea != null ? ` · 分母外 ${areaText(result.excludedArea)}` : ''}。` : ` 候选地面分母 ${areaText(totalArea())}。`;
    fit(); selectLayer(state.layerIndex, true); renderComparison();
  }
  function selectLayer(index, initializeResult = false) {
    if (!initializeResult && (flightActive() || startingFlight())) return;
    stopPlayback(); state.layerIndex = index; state.preferredHeight = layer().height; state.viewSequence++; state.selectedLeg = null;state.selectedCandidateSegment=null;
    state.view = layer().currentView || null;
    const candidates = layer().candidates || [];
    const pose = state.view?.pose || route().points?.[0];
    state.candidate = candidates.find(candidate => candidate.id === state.view?.candidate) ||
      (pose ? candidates.find(candidate => Math.hypot(candidate.x - pose.x, candidate.y - pose.y) < .05) || {id: null, x: pose.x, y: pose.y, z: pose.z} : candidates[0]) || null;
    state.time = numeric(route().duration); state.rasterCache.delete('dynamic');
    document.querySelectorAll('[data-height]').forEach(button => {
      const active = Number(button.dataset.height) === Number(layer().height);
      button.classList.toggle('active', active); button.setAttribute('aria-pressed', String(active));
    });
    updateMapBadge();
    $('timeline').max = Math.max(.1, numeric(route().duration)); $('timeline').value = state.time;
    $('timeline').disabled = !route().points?.length; $('play').disabled = !route().points?.length;
    $('yaw').disabled = !state.candidate; $('pitch').disabled = !state.candidate;
    $('showView').disabled = !state.candidate; $('setStart').disabled = !state.candidate || state.busy;
    const firstView = state.candidate?.views?.[0] || {};
    setOrientation(state.view?.pose?.yaw ?? pose?.yaw ?? firstView.yaw ?? 0, state.view?.pose?.pitch ?? pose?.pitch ?? firstView.pitch ?? -45);
    renderPose(); renderMetrics(); renderComparison(); updateTimeline(); updateLegend(); renderMapAssets(); requestDraw();
    renderLive();
    if (!state.view && state.candidate) requestView();
  }
  function renderMetrics() {
    const potential = percentage(layer().visibleUnion);
    const coveredArea = numeric(route().coveredArea, areaOfIds(cells(), route().visibleCells));
    const coverage = percentOf(coveredArea, totalArea());
    $('potentialMetric').innerHTML = `${fmt(potential, 1)}<small>%</small>`;
    const opticalMode = state.result.options?.cameraOcclusion === false ? '忽略遮挡' : '计入遮挡';
    $('potentialDetail').textContent = `${areaText(areaOfIds(cells(), layer().visibleUnion))} · ${fmt(layer().candidates?.length || 0)} 个候选视点 · ${opticalMode}`;
    $('routeMetric').innerHTML = `${fmt(coverage, 1)}<small>%</small>`;
    const checked = route().occlusionCheck;
    $('routeDetail').textContent = checked ? `忽略遮挡 · 同航线计入遮挡后 ${fmt(checked.coverage * 100, 2)}%`
      : `${areaText(coveredArea)} · ${opticalMode} · 含返程`;
    $('durationMetric').innerHTML = `${fmt(route().duration)}<small>s</small>`;
    const budget = resultBudget();
    $('durationDetail').textContent = `预算 ${predictionBudgetText(budget)} · 航程 ${fmt(route().distance)} m`;
    $('potentialMeter').style.width = `${potential}%`; $('routeMeter').style.width = `${coverage}%`;
    const start = route().points?.[0];
    $('routeStopNote').hidden = !start;
    if (start) {
      const reason = route().stopReason;
      const readableReason = routeStopReasons[reason] || (typeof reason === 'string' && /[\u4e00-\u9fff]/.test(reason) ? reason.replace(/[。；]+$/, '') : '当前航线在采样视点与预算约束下结束');
      const allowance = budget === null ? '预测航线不限时。' : `预算剩余 ${fmt(route().budgetRemaining ?? Math.max(0, budget - numeric(route().duration)), 1)} 秒。`;
      const rejected = route().budgetRejectedInsertions;
      $('routeStopNote').textContent = `${allowance}${readableReason}。${Number.isInteger(rejected) ? `初选因超时排除了 ${fmt(rejected)} 个插入方案。` : ''}`;
    }
    if (start) $('startNote').textContent = `规划起点：${state.start ? '指定' : '自动安全起点'} (${fmt(start.x, 1)}, ${fmt(start.y, 1)}) m。`;
    else {
      const reason = route().status === 'no-common-safe-start' ? '没有适用于三个高度的共同安全起点' : '当前起点无法连接到安全航线';
      $('startNote').textContent = reason;
      $('routeDetail').textContent = '未生成可行航线；潜在可见性仍可检查';
      $('durationDetail').textContent = reason;
    }
  }
  function resultBudget() {
    const result = state.result;
    const source = [result?.options, result?.parameters, result?.settings, result?.config, result].find(item => item?.budget !== undefined);
    return predictionBudgetSeconds(source ? source.budget : $('budget').value);
  }
  function renderComparison() {
    $('comparisonRows').replaceChildren();
    $('comparisonHeading').textContent = state.result.layers.length === 1 ? `当前预算 · ${fmt(state.result.layers[0].height)} m` : `同一预算，${fmt(state.result.layers.length)} 个高度`;
    state.result.layers.forEach((entry, index) => {
      const tr = document.createElement('tr'); tr.dataset.layer = index; tr.className = index === state.layerIndex ? 'selected' : ''; tr.tabIndex = 0;
      tr.setAttribute('aria-label', `切换至 ${entry.height} 米高度`);
      const area = numeric(entry.route?.coveredArea, areaOfIds(cells(), entry.route?.visibleCells));
      [`${entry.height} m`, `${fmt(percentage(entry.visibleUnion), 1)}%`, areaText(area), `${fmt(percentOf(area, totalArea()), 1)}%`, `${fmt(entry.route?.duration)} s`].forEach((text, i) => {
        const td = document.createElement('td'); td.textContent = text;
        if (i === 0 && index === state.layerIndex) td.append(Object.assign(document.createElement('span'), {className: 'row-dot'}));
        tr.append(td);
      });
      tr.onclick = () => selectLayer(index);
      tr.onkeydown = event => { if (event.key === 'Enter' || event.key === ' ') { event.preventDefault(); selectLayer(index); } };
      $('comparisonRows').append(tr);
    });
    $('comparisonBudget').textContent = predictionBudgetText(resultBudget());
    const knownArea = numeric(state.result.knownTargetArea, cells().reduce((sum, cell) => sum + (cell.known === false || cell.known === 0 ? 0 : numeric(cell.area)), 0));
    $('comparisonNote').textContent = `统一候选地面分母 ${areaText(totalArea())}；其中已知几何 ${areaText(knownArea)}。点击一行切换高度。`;
  }
  function setOrientation(yaw, pitch) {
    yaw = ((numeric(yaw) + 180) % 360 + 360) % 360 - 180;
    $('yaw').value = yaw; $('pitch').value = clamp(numeric(pitch, -45), -90, -5);
    $('yawLabel').textContent = `${fmt(yaw)}°`; $('pitchLabel').textContent = `${fmt($('pitch').value)}°`;
  }
  function renderPose() {
    const pose = state.view?.pose || state.candidate;
    $('candidateLabel').textContent = state.candidate ? state.candidate.id == null ? '安全起点' : `视点 ${state.candidate.id}` : '无安全候选视点';
    $('posePosition').textContent = pose ? `X ${fmt(pose.x, 1)} · Y ${fmt(pose.y, 1)} · Z ${fmt(pose.z, 1)} m` : '当前高度未找到安全视点';
    $('viewVisible').textContent = state.view ? areaText(areaOfIds(cells(), state.view.visibleCells)) : '—';
    $('viewBlocked').textContent = state.result?.options?.cameraOcclusion === false ? '已忽略'
      : state.view ? areaText(areaOfIds(cells(), state.view.blockedCells)) : '—';
    $('viewUnknown').textContent = state.view ? areaText(areaOfIds(cells(), state.view.unknownCells)) : '—';
  }
  async function requestView() {
    if (!state.id || !state.candidate) return;
    const sequence = ++state.viewSequence, candidate = state.candidate;
    state.pendingView?.abort(); state.pendingView = new AbortController();
    $('viewStatus').textContent = '正在更新当前视场…';
    try {
      const location = candidate.id == null ? {x: candidate.x, y: candidate.y} : {candidate: candidate.id};
      const view = await api('view', {id: state.id, layer: state.layerIndex, ...location, yaw: numeric($('yaw').value), pitch: numeric($('pitch').value)}, {signal: state.pendingView.signal});
      if (sequence !== state.viewSequence) return;
      state.view = view; state.rasterCache.delete('dynamic');
      $('viewStatus').textContent = '当前视场已更新；未改变全域预测与规划航线。';
      renderPose(); renderWorkflow(); requestDraw();
    } catch (error) {
      if (error.name === 'AbortError' || sequence !== state.viewSequence) return;
      $('viewStatus').textContent = `当前视场更新失败：${error.message}`;
    }
  }
  function selectCandidate(candidate) {
    state.candidate = candidate; state.view = null; state.viewSequence++; state.rasterCache.delete('dynamic'); state.workflowStep=4;
    $('setStart').disabled = state.busy || flightActive(); $('showView').disabled = false;
    renderPose(); setMode('currentView'); requestView();
    $('inspectionText').textContent = `已选择虚拟视点 ${candidate.id}，高度 ${layer().height} m。拖动朝向或俯仰角检查周围可见性；需要改变航线起点时使用左侧按钮。`;
  }
  function setMode(mode) {
    state.mode = mode;
    document.querySelectorAll('[data-mode]').forEach(button => { const active = button.dataset.mode === mode; button.classList.toggle('active', active); button.setAttribute('aria-pressed', String(active)); });
    $('mapTitle').textContent = modeInfo[mode][0]; $('mapDescription').textContent = modeInfo[mode][1];
    updateMapBadge(); updateLegend(); renderMapAssets(); requestDraw();
  }
  function updateLegend() {
    const lists = {
      ground: [['elevation', '地面 ENU 高程：低 → 高'], ['unknown', '未知几何']],
      obstacle: [['elevation', '顶部 ENU 高程：低 → 高'], ['unknown', '未知几何']],
      flyable: [['native-free', '当前高度满足安全间距'], ['native-unsafe', '该高度不满足安全间距（非遮挡）'], ['unknown', '未知几何']],
      opportunity: [['opp0', '0：当前候选未找到可见机会'], ['opp1', '1 个 P'], ['opp2', '2 个 P'], ['opp3', '3 个 P'], ['opp4', '≥4 个 P'], ['unknown', '评估单元含未知']],
      currentView: [['visible', '当前预测可见'], ['blocked', '当前视场内遮挡'], ['unviewed', '范围内但视场外'], ['outside', '超出观测距离'], ['unknown', '评估单元或视线几何未知']],
      route: [['visible', '截至此刻的预期覆盖'], ['unviewed', '尚未预测覆盖'], ['unknown', '未知几何'], ['route', '含返程的计划航线']],
      live: [['actual', '本会话已观测地面 G'], ['blocked', '当前视场内遮挡'], ['upper', '上层已见 · 下层未确认'], ['quality', '深度支持 · GSD / 入射角不足'], ['unknown', '几何或深度未确认'], ['unviewed', '尚未观测'], ['actual-trail', '实际轨迹'], ['planned-live', state.live?.routeExecution || state.live?.plan?.routeExecution ? '已下发紫色航线（未实测）' : '动态计划（未实测）']],
    };
    $('legend').replaceChildren();
    if (state.result?.options?.cameraOcclusion === false) {
      lists.currentView = lists.currentView.filter(([type]) => type !== 'blocked');
      lists.currentView[0][1] = '当前视场内的已知地面（忽略遮挡）';
      lists.currentView[lists.currentView.length - 1][1] = '地面几何未知';
    }
    if (nativeOverlay() && ['ground', 'obstacle'].includes(state.mode)) {
      const key = state.mode === 'ground' ? ({domain:'GDomain',review:'GReview'}[mapVariant()]||'G') : mapVariant()==='relative'?'HRelative':'H';
      const info = state.mapManifest.rasters[key], range = info?.colorRange;
      if (mapVariant()==='relative') lists.obstacle[0][1]='顶部相对地面高度：低 → 高';
      if (Array.isArray(range) && range.length === 2) lists[state.mode][0][1] += ` · ${fmt(range[0], 1)} → ${fmt(range[1], 1)} m`;
      if (Array.isArray(info?.classes)) lists[state.mode]=info.classes.map(c=>['',`${c.label} · ${areaText(c.area)}`,c.color]);
    }
    const flightClasses=state.mapManifest?.layers?.find(item=>item.heightAboveDatum===layer()?.height)?.flyabilityClasses;
    if (nativeOverlay()&&state.mode==='flyable'&&Array.isArray(flightClasses)) lists.flyable=flightClasses.map(c=>['',`${c.label} · ${areaText(c.area)}`,c.color]);
    const entries = state.mode === 'live' && liveValidity().recorded ? lists.live.filter(([type]) => !['blocked', 'planned-live'].includes(type)).map(([type, text]) => [type, type === 'actual' ? '累计实测地面 G' : type==='quality'?'末帧 GSD / 入射角不足':text]) : lists[state.mode];
    const markerEntries=state.mode==='live'?[]:[...($('showCandidates').checked?[['p-initial','初始 P'],['p-adaptive','自适应 P'],['p-key','互补关键 P']]:[]),...($('showSamples').checked?[['sample','A 代表点 / 单元边界']]:[])];
    [...entries,...markerEntries].forEach(([type, text, color]) => {
      const span = document.createElement('span'), swatch=Object.assign(document.createElement('i'), {className: type}); if(color) swatch.style.background=color;
      span.append(swatch, document.createTextNode(text)); $('legend').append(span);
    });
  }
  function updateTimeline() {
    const duration = numeric(route().duration);
    $('timeLabel').textContent = `${fmt(state.time)} / ${fmt(duration)} s`;
    const preview = previewAt(route(), state.time);
    $('scrubCoverage').textContent = `预期覆盖 ${fmt(percentage(preview.visibleCells), 1)}% · 预测预演`;
    state.rasterCache.delete('dynamic'); requestDraw();
  }
  function stopPlayback() { state.playing = false; $('play').textContent = '▶ 预演'; }
  function play() {
    if (state.playing) { stopPlayback(); return; }
    if (!route().points?.length) return;
    if (state.time >= numeric(route().duration)) state.time = 0;
    state.playing = true; $('play').textContent = 'Ⅱ 暂停'; setMode('route');
    let previous = performance.now();
    const tick = now => {
      if (!state.playing) return;
      state.time = Math.min(numeric(route().duration), state.time + (now - previous) / 1000 * Math.max(5, numeric(route().duration) / 25));
      previous = now; $('timeline').value = state.time; updateTimeline();
      if (state.time >= numeric(route().duration)) stopPlayback(); else requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }
  function fit() {
    const b = sceneBounds(state.result); state.center = [(b[0] + b[2]) / 2, (b[1] + b[3]) / 2];
    state.scale = Math.min((state.width - 62) / (b[2] - b[0]), (state.height - 50) / (b[3] - b[1]));
    requestDraw();
  }
  function screen(x, y) { return [state.width / 2 + (x - state.center[0]) * state.scale, state.height / 2 - (y - state.center[1]) * state.scale]; }
  function world(x, y) { return [state.center[0] + (x - state.width / 2) / state.scale, state.center[1] - (y - state.height / 2) / state.scale]; }
  function zoom(factor, anchor = [state.width / 2, state.height / 2]) {
    const before = world(...anchor); state.scale = clamp(state.scale * factor, .03, 70); const after = world(...anchor);
    state.center[0] += before[0] - after[0]; state.center[1] += before[1] - after[1]; requestDraw();
  }
  function requestDraw() {
    if (state.mapRequested) return;
    state.mapRequested = true; requestAnimationFrame(() => { state.mapRequested = false; draw(); });
  }
  function gradient(t, start, end) { return `rgb(${start.map((value, i) => Math.round(value + (end[i] - value) * clamp(t, 0, 1))).join(',')})`; }
  function raster() {
    const dynamic = ['route', 'currentView'].includes(state.mode);
    const key = state.mode === 'live' ? 'live' : dynamic ? 'dynamic' : `${state.mode}:${state.layerIndex}`;
    const saved = state.rasterCache.get(key);
    if (saved?.mode === state.mode && saved.layerIndex === state.layerIndex) return saved.canvas;
    const b = sceneBounds(state.result), width = b[2] - b[0], height = b[3] - b[1];
    const output = document.createElement('canvas'), scale = 1700 / Math.max(width, height);
    output.width = Math.ceil(width * scale); output.height = Math.ceil(height * scale);
    const context = output.getContext('2d');
    const fill = (bounds, color) => { context.fillStyle = color; context.fillRect((bounds[0] - b[0]) * scale, (b[3] - bounds[3]) * scale, Math.max(.7, (bounds[2] - bounds[0]) * scale + .3), Math.max(.7, (bounds[3] - bounds[1]) * scale + .3)); };
    if (state.mode === 'live') {
      if (!liveValidity().valid) fill(b, '#d5ddda');
      else {
        const evidence = state.live.evidence, native = liveEvidenceStates(evidence), historical = liveValidity().recorded;
        const palette = {0: '#dce2de', 1: colors.unviewed, 2: colors.actual, 3: colors.blocked, 4: colors.unknown, 5: colors.quality, 6: '#69a8da'};
        for (let index = 0; index < native.states.length; index++) {
          const bounds = nativeCellBounds(evidence.grid, index);
          if (!bounds || bounds[2] <= bounds[0] || bounds[3] <= bounds[1]) continue;
          fill(bounds, palette[historical && native.states[index] === 3 ? 1 : native.states[index]] || colors.unknown);
          if (!historical && native.seen.has(index) && native.blocked.has(index)) {
            const mid = (bounds[0] + bounds[2]) / 2;
            fill([mid, bounds[1], bounds[2], bounds[3]], colors.blocked);
          } else if(native.seen.has(index)&&native.quality.has(index)) {
            fill([bounds[0],bounds[1],bounds[2],bounds[1]+(bounds[3]-bounds[1])*.18],colors.quality);
          }
        }
      }
    } else if (['ground', 'obstacle', 'flyable'].includes(state.mode)) {
      const grid = state.result.displayGrid || state.result.world;
      const gb = grid.bounds || b, resolution = numeric(grid.resolution, 2), n = numeric(grid.width) * numeric(grid.height);
      const safe = new Set(layer().safeCells || []), ground = grid.ground || [], surface = grid.surface || [];
      const heightValue = i => state.mode === 'ground' ? numeric(ground[i]) : numeric(surface[i]);
      let min = Infinity, max = -Infinity;
      for (let i = 0; i < n; i++) { if (!displayCellKnown(grid, i, state.mode)) continue; const value = heightValue(i); min = Math.min(min, value); max = Math.max(max, value); }
      for (let i = 0; i < n; i++) {
        let color = colors.unknown;
        const known = displayCellKnown(grid, i, state.mode);
        if (known && state.mode === 'flyable') color = safe.has(i) ? '#6c9bca' : '#d89b6b';
        else if (known) {
          const value = heightValue(i);
          color = gradient((value - min) / Math.max(1, max - min), [35, 137, 171], [240, 177, 67]);
        }
        const x = gb[0] + i % grid.width * resolution, y = gb[1] + Math.floor(i / grid.width) * resolution;
        fill([x, y, Math.min(x + resolution, gb[2]), Math.min(y + resolution, gb[3])], color);
      }
    } else {
      const view = state.view || {}, preview = previewAt(route(), state.time);
      const visible = new Set(state.mode === 'route' ? preview.visibleCells : view.visibleCells || []);
      const blocked = new Set(state.mode === 'currentView' ? view.blockedCells || [] : []);
      const unknown = new Set(state.mode === 'currentView' ? view.unknownCells || [] : []);
      const opportunity = state.opportunitySource==='reachable'?layer().analysis?.reachableOpportunity:layer().opportunity;
      const outsideRange=new Set(view.outsideRangeCells||[]);
      const opportunityColors=['#f5efe4','#d5e9fa','#98c9e8','#4c99c5','#355b95'];
      cells().forEach((cell, index) => {
        let color = colors.unviewed;
        if (cell.known === false || cell.known === 0 || unknown.has(index)) color = colors.unknown;
        else if (state.mode === 'opportunity') color = opportunity ? opportunityColors[Number(opportunityClass(opportunity[index]))] : colors.unknown;
        else if (state.mode !== 'opportunity' && visible.has(index)) color = colors.visible;
        else if (state.mode === 'currentView' && blocked.has(index)) color = colors.blocked;
        else if (state.mode === 'currentView' && outsideRange.has(index)) color = colors.outside;
        const b = cellBounds(cell), r = state.result.world.resolution;
        if (!cell.runs) { fill(b,color); return; }
        for (let i=0;i<cell.runs.length;i+=3) {
          const y = b[1]+cell.runs[i]*r;
          fill([b[0]+cell.runs[i+1]*r,y,b[0]+cell.runs[i+2]*r,y+r],color);
        }
      });
    }
    state.rasterCache.set(key, {canvas: output, mode: state.mode, layerIndex: state.layerIndex});
    return output;
  }
  function draw() {
    ctx.clearRect(0, 0, state.width, state.height);
    ctx.fillStyle = '#eaf0e9'; ctx.fillRect(0, 0, state.width, state.height);
    drawGrid();
    if (!state.result) return;
    const b = sceneBounds(state.result), tl = screen(b[0], b[3]), br = screen(b[2], b[1]);
    ctx.save(); ctx.shadowColor = '#294f3925'; ctx.shadowBlur = 18; ctx.fillStyle = '#f5f3e8'; ctx.fillRect(tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]); ctx.restore();
    if (state.background) { ctx.imageSmoothingEnabled = true; ctx.imageSmoothingQuality = 'high'; ctx.globalAlpha = numeric($('imageOpacity').value)/100; ctx.drawImage(state.background, tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]); ctx.globalAlpha = 1; }
    ctx.save(); ctx.beginPath(); ctx.rect(tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]); ctx.clip();
    const hd = state.imageryInfo?.detail;
    if (hd && (br[0]-tl[0])*(window.devicePixelRatio||1)/(b[2]-b[0])>8) {
      ctx.globalAlpha=numeric($('imageOpacity').value)/100;
      for (const tile of hd.sources) {
        const [x,y,X,Y]=tile.bounds, [l,t]=screen(x,Y),[r,bot]=screen(X,y);
        if (r<0 || bot<0 || l>state.width || t>state.height) continue;
        let im=detailImages.get(tile.id);
        if (!im) {
          im=new Image(); im.onload=requestDraw;
          im.src=`/api/prediction/detail-image?scene=${encodeURIComponent(state.scene)}&tile=${encodeURIComponent(tile.id)}&v=${encodeURIComponent(hd.revision)}`;
        }
        detailImages.delete(tile.id); detailImages.set(tile.id,im);
        if (im.complete && im.naturalWidth) ctx.drawImage(im,l,t,r-l,bot-t);
      }
      while(detailImages.size>24) detailImages.delete(detailImages.keys().next().value);
      ctx.globalAlpha=1;
    }
    const native = nativeOverlay();
    ctx.globalAlpha = numeric($('overlayOpacity').value)/100;
    ctx.imageSmoothingEnabled = false; ctx.drawImage(native || raster(), tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]); ctx.globalAlpha = 1;
    if (['route', 'opportunity'].includes(state.mode)) drawRoute(state.mode === 'route');
    if (state.mode!=='live'&&$('showSamples').checked) drawSamples();
    if (state.mode === 'live') drawLiveTracks(); else drawCandidates();
    if (state.mode === 'currentView') drawCamera();
    ctx.restore();
    ctx.strokeStyle = '#8ba68d90'; ctx.lineWidth = 1; ctx.strokeRect(tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]);
    drawScale();
  }
  function drawLiveTracks() {
    const validity = liveValidity();
    if (!validity.valid) { labelAt(validity.reason, 20, state.height / 2, '#61776d'); return; }
    const live = state.live;
    const pointsOf = value => (Array.isArray(value) ? value : value?.points || value?.route?.points || []).map(point => point.pose || (Array.isArray(point.position) ? {x: point.position[0], y: point.position[1], z: point.position[2]} : point)).filter(validLivePose);
    const path = (points, color, dashed = false) => {
      if (!points.length) return;
      ctx.strokeStyle = color; ctx.lineWidth = dashed ? 2 : 2.8; ctx.lineJoin = 'round'; ctx.setLineDash(dashed ? [7, 5] : []); ctx.beginPath();
      points.forEach((point, index) => { const xy = screen(point.x, point.y); index ? ctx.lineTo(...xy) : ctx.moveTo(...xy); });
      ctx.stroke(); ctx.setLineDash([]);
    };
    if (!validity.recorded) path(pointsOf(live.plan), '#8961b4', true);
    path(pointsOf(live.trail), '#075b63');
    const lastPosition = validity.recorded && !validity.poseFresh;
    const pose = lastPosition ? live.evidence.vehiclePose || pointsOf(live.trail).at(-1) || live.vehiclePose : live.vehiclePose, [x, y] = screen(pose.x, pose.y);
    ctx.save(); ctx.translate(x, y); ctx.rotate(numeric(pose.yaw) * Math.PI / 180);
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 5; ctx.beginPath(); ctx.moveTo(-8, -8); ctx.lineTo(8, 8); ctx.moveTo(8, -8); ctx.lineTo(-8, 8); ctx.stroke();
    ctx.strokeStyle = '#08545b'; ctx.lineWidth = 2.5; ctx.stroke();
    for (const dx of [-8, 8]) for (const dy of [-8, 8]) { ctx.beginPath(); ctx.arc(dx, dy, 3, 0, Math.PI * 2); ctx.fillStyle = '#fff'; ctx.fill(); ctx.stroke(); }
    ctx.beginPath(); ctx.moveTo(0, -11); ctx.lineTo(4, 3); ctx.lineTo(-4, 3); ctx.closePath(); ctx.fillStyle = '#087b79'; ctx.fill(); ctx.restore();
    labelAt(lastPosition ? '末次实测位置' : '真实无人机', x + 15, y + 14, '#075b63');
  }
  function drawGrid() {
    const step = 40; ctx.strokeStyle = '#9bb3a419'; ctx.lineWidth = 1; ctx.beginPath();
    for (let x = 0; x < state.width; x += step) { ctx.moveTo(x + .5, 0); ctx.lineTo(x + .5, state.height); }
    for (let y = 0; y < state.height; y += step) { ctx.moveTo(0, y + .5); ctx.lineTo(state.width, y + .5); } ctx.stroke();
  }
  function drawScale() {
    const ideal = 90 / state.scale, power = 10 ** Math.floor(Math.log10(ideal));
    const distance = [1, 2, 5, 10].map(x => x * power).reduce((best, x) => Math.abs(x - ideal) < Math.abs(best - ideal) ? x : best);
    $('scale').firstElementChild.style.width = `${distance * state.scale}px`;
    $('scale').lastElementChild.textContent = `${fmt(distance, distance < 1 ? 1 : 0)} m`;
  }
  function drawCandidates() {
    if (!$('showCandidates').checked) return;
    const candidates = layer().candidates || [];
    ctx.globalAlpha = state.mode === 'route' ? .55 : .95;
    for (const candidate of candidates) {
      const [x, y] = screen(candidate.x, candidate.y);
      if (x < -5 || y < -5 || x > state.width + 5 || y > state.height + 5) continue;
      const adaptive=candidate.sampling==='adaptive-gap',key=candidate.keySelected===true,radius=key?4.5:adaptive?3.8:2.8;
      ctx.fillStyle=key?'#f59b3e':adaptive?'#fff':'#347ea9';ctx.strokeStyle=key?'#8f591b':adaptive?'#8a4fc1':'#fff';ctx.lineWidth=adaptive?1.8:1;
      ctx.beginPath(); if(key){ctx.moveTo(x,y-radius);ctx.lineTo(x+radius,y);ctx.lineTo(x,y+radius);ctx.lineTo(x-radius,y);ctx.closePath();}else ctx.arc(x,y,radius,0,Math.PI*2);ctx.fill();ctx.stroke();
      if(state.workflowStep===7&&key&&state.mode!=='route'){ctx.font='600 9px "Segoe UI",sans-serif';ctx.textAlign='left';ctx.fillStyle='#77501e';ctx.fillText(String(candidate.keyRank),x+6,y-3);}
    }
    if(state.workflowStep===6) for(const trial of layer().analysis?.adaptiveTrials||[]){if(trial.accepted)continue;const[x,y]=screen(trial.x,trial.y);ctx.strokeStyle='#986b88';ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(x-3,y-3);ctx.lineTo(x+3,y+3);ctx.moveTo(x+3,y-3);ctx.lineTo(x-3,y+3);ctx.stroke();}
    ctx.globalAlpha = 1;
    if (state.candidate && state.mode !== 'route') {
      const [x, y] = screen(state.candidate.x, state.candidate.y);
      ctx.beginPath(); ctx.arc(x, y, 8, 0, Math.PI * 2); ctx.fillStyle = '#ffffffdd'; ctx.fill(); ctx.lineWidth = 1.5; ctx.strokeStyle = '#147e75'; ctx.stroke();
      ctx.beginPath(); ctx.arc(x, y, 3.5, 0, Math.PI * 2); ctx.fillStyle = '#087f75'; ctx.fill();
    }
  }
  function drawSamples() {
    ctx.save();ctx.strokeStyle='#4e71864d';ctx.fillStyle='#365e7da6';ctx.lineWidth=.65;
    for(const cell of cells()){
      const bounds=cellBounds(cell),[left,top]=screen(bounds[0],bounds[3]),[right,bottom]=screen(bounds[2],bounds[1]);
      if(right<0||bottom<0||left>state.width||top>state.height)continue;
      if(right-left>=4&&bottom-top>=4)ctx.strokeRect(left,top,right-left,bottom-top);
      const[x,y]=screen(cell.x,cell.y);ctx.beginPath();ctx.arc(x,y,right-left>=8?1.8:.9,0,Math.PI*2);ctx.fill();
    }
    ctx.restore();
  }
  function drawRoute(full) {
    const points = route().points || []; if (!points.length) return;
    ctx.strokeStyle = full ? '#755398' : '#76599b99'; ctx.lineWidth = full ? 2.5 : 1.5; ctx.lineJoin = 'round';
    ctx.setLineDash(full ? [] : [5, 4]); ctx.beginPath();
    points.forEach((point, i) => { const xy = screen(point.x, point.y); i ? ctx.lineTo(...xy) : ctx.moveTo(...xy); }); ctx.stroke(); ctx.setLineDash([]);
    if (!full) return;
    const last = points.at(-1), first = points[0];
    const returnIncluded = route().returnIncluded !== false && Math.hypot(last.x - first.x, last.y - first.y) < 1;
    const observedPositions = new Set();
    const observationPoints = [];
    for (const frame of route().frames || []) {
      if (frame.kind !== 'observe') continue;
      const point = frame.pose || frame.point;
      if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) continue;
      const position = `${point.x.toFixed(3)},${point.y.toFixed(3)}`;
      if (observedPositions.has(position) || Math.hypot(point.x - first.x, point.y - first.y) < .05) continue;
      observedPositions.add(position); observationPoints.push(point);
    }
    const marker = (point, text, start = false) => {
      const [x, y] = screen(point.x, point.y);
      ctx.beginPath(); ctx.arc(x, y, start ? 10 : 8, 0, Math.PI * 2); ctx.fillStyle = start ? '#6a4c91' : '#faf8ff'; ctx.fill(); ctx.strokeStyle = '#896ca7'; ctx.lineWidth = 1.3; ctx.stroke();
      ctx.fillStyle = start ? '#fff' : '#715193'; ctx.font = '600 9px "Segoe UI",sans-serif'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillText(text, x, y + .3);
    };
    observationPoints.forEach((point, index) => {
      marker(point, String(index + 1));
      const [x,y]=screen(point.x,point.y),yaw=numeric(point.yaw)*Math.PI/180;
      ctx.strokeStyle='#694391';ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+Math.sin(yaw)*17,y-Math.cos(yaw)*17);ctx.stroke();
    });
    const selected=route().legs?.[state.selectedLeg];
    if(state.workflowStep===8&&selected?.points?.length){ctx.strokeStyle='#cf5ea4';ctx.lineWidth=4;ctx.beginPath();selected.points.forEach((p,i)=>{const xy=screen(p.x,p.y);i?ctx.lineTo(...xy):ctx.moveTo(...xy);});ctx.stroke();const p=selected.points[Math.floor(selected.points.length/2)],xy=screen(p.x,p.y);labelAt(`航段 ${state.selectedLeg+1} · 新增 ${fmt(selected.newArea)} m²`,xy[0]+7,xy[1]-26,'#9e3475');}
    const candidateSegment=layer().analysis?.candidateSegments?.[state.selectedCandidateSegment];
    if(state.workflowStep===8&&state.segmentSource==='candidates'&&candidateSegment?.points?.length){ctx.strokeStyle='#c45b9f';ctx.lineWidth=3;ctx.setLineDash([5,4]);ctx.beginPath();candidateSegment.points.forEach((p,i)=>{const xy=screen(p.x,p.y);i?ctx.lineTo(...xy):ctx.moveTo(...xy);});ctx.stroke();ctx.setLineDash([]);const p=candidateSegment.points[Math.floor(candidateSegment.points.length/2)],xy=screen(p.x,p.y);labelAt(`候选段 ${state.selectedCandidateSegment+1} · ${candidateSegment.usedInFinalRoute?'最终采用':'仅评估'}`,xy[0]+7,xy[1]-26,'#9e3475');}
    marker(first, 'S', true);
    const [sx, sy] = screen(first.x, first.y); labelAt(returnIncluded ? '起点 / 返程' : '起点', sx + 14, sy - 13, '#73528c');
    if (!returnIncluded) { const [ex, ey] = screen(last.x, last.y); marker(last, ''); labelAt('终点', ex + 12, ey - 12, '#73528c'); }
    const preview = previewAt(route(), state.time), pose = preview.frame?.pose || preview.frame?.point;
    if (pose && typeof pose === 'object' && Number.isFinite(pose.x)) {
      const [x, y] = screen(pose.x, pose.y); ctx.beginPath(); ctx.arc(x, y, 13, 0, Math.PI * 2); ctx.strokeStyle = '#5e3e8a'; ctx.lineWidth = 2; ctx.stroke();
      ctx.beginPath(); ctx.arc(x, y, 4, 0, Math.PI * 2); ctx.fillStyle = '#5e3e8a'; ctx.fill();
    }
  }
  function labelAt(text, x, y, color) {
    ctx.font = '10px "Microsoft YaHei",sans-serif'; const width = ctx.measureText(text).width + 12;
    ctx.fillStyle = '#fffffff0'; ctx.fillRect(x, y, width, 21); ctx.fillStyle = color; ctx.textAlign = 'left'; ctx.textBaseline = 'middle'; ctx.fillText(text, x + 6, y + 10.5);
  }
  function drawCamera() {
    const pose = state.view?.pose || state.candidate; if (!pose) return;
    const [x, y] = screen(pose.x, pose.y), yaw = numeric($('yaw').value) * Math.PI / 180;
    // Scene camera yaw: zero points north, positive angles turn clockwise toward east.
    const angle = yaw - Math.PI / 2;
    const settings = state.result.options || state.result.parameters || state.result.settings || {};
    const range = numeric(settings.maxRange, 200) * state.scale, hfov = numeric(settings.hfov, 120) * Math.PI / 180;
    ctx.beginPath(); ctx.moveTo(x, y); ctx.arc(x, y, range, angle - hfov / 2, angle + hfov / 2); ctx.closePath();
    ctx.fillStyle = '#0b958d0a'; ctx.fill(); ctx.strokeStyle = '#087f7875'; ctx.lineWidth = 1; ctx.setLineDash([4, 4]); ctx.stroke(); ctx.setLineDash([]);
    ctx.save(); ctx.translate(x, y); ctx.rotate(angle); ctx.beginPath(); ctx.moveTo(15, 0); ctx.lineTo(-7, -6); ctx.lineTo(-4, 0); ctx.lineTo(-7, 6); ctx.closePath(); ctx.fillStyle = '#066d69'; ctx.fill(); ctx.strokeStyle = 'white'; ctx.lineWidth = 1.3; ctx.stroke(); ctx.restore();
    labelAt('虚拟相机 · 预测', x + 14, y + 13, '#2b756b');
  }
  function candidateAt(x, y) {
    if (!$('showCandidates').checked) return null;
    let best = null, distance = 9;
    for (const candidate of layer()?.candidates || []) { const xy = screen(candidate.x, candidate.y), d = Math.hypot(xy[0] - x, xy[1] - y); if (d < distance) { best = candidate; distance = d; } }
    return best;
  }
  function cellAt(x, y) {
    const [wx, wy] = world(x, y);
    const index = cells().findIndex(cell => cellContains(cell,wx,wy,state.result.world.resolution));
    return index < 0 ? null : {cell: cells()[index], index};
  }
  function inspect(x, y) {
    if (state.mode === 'live') {
      if (!liveValidity().valid) { $('inspectionText').textContent = liveValidity().reason; return; }
      const grid = state.live.evidence.grid, [wx, wy] = world(x, y), b = grid.bounds;
      if (wx < b[0] || wx >= b[2] || wy < b[1] || wy >= b[3]) { $('inspectionText').textContent = '当前位置不在实测原生网格内。'; return; }
      const index = Math.floor((wy - b[1]) / grid.resolution) * grid.width + Math.floor((wx - b[0]) / grid.resolution);
      const native = liveEvidenceStates(state.live.evidence), labels = {0: '不在已建模地面分母内', 1: '尚未观测', 2: '本会话已观测地面', 3: '末次有效帧视场内遮挡', 4: '地面未知', 5:'深度支持但GSD或入射角不足',6: '上层已观测，下层地面未确认'};
      $('inspectionText').textContent = `实测原生单元 ${index} · E ${fmt(wx, 1)} / N ${fmt(wy, 1)} m · ${labels[native.states[index]] || '未知'}${native.seen.has(index) && native.blocked.has(index) ? '；末帧被遮挡，保留历史观测' : native.seen.has(index)&&native.quality.has(index)?'；末帧质量不足，保留已有绿色证据':''}。实测记录不受预测高度或时间轴影响。`;
      return;
    }
    const candidate = candidateAt(x, y); if (candidate) { selectCandidate(candidate); return; }
    const hit = cellAt(x, y); if (!hit) { $('inspectionText').textContent = '当前位置不在目标地面评估单元内。'; return; }
    const {cell, index} = hit, known = !(cell.known === false || cell.known === 0);
    let view = '未进入当前预测视场';
    if (state.view?.visibleCells?.includes(index)) view = '当前预测可见';
    else if (state.view?.blockedCells?.includes(index)) view = '当前视场内存在遮挡';
    else if (state.view?.unknownCells?.includes(index)) view = '当前视场内几何未知';
    const visibleCandidates=(layer().candidates||[]).filter(c=>c.visibleCells?.includes(index)&&(state.opportunitySource!=='reachable'||c.reachableFromStart===true));
    $('inspectionText').textContent = `A ${cell.id ?? index} · E ${fmt(cell.x, 1)} / N ${fmt(cell.y, 1)} m · 地面 Z ${Number.isFinite(cell.z)?fmt(cell.z,1)+' m':'未知'} · 面积权重 ${areaText(cell.area)}。${known ? `${state.opportunitySource==='reachable'?'起点可达':'全部'}机会 ${visibleCandidates.length} 个 P（各 P 多朝向并集）；${view}。` : '几何未知，不能确认可见性。'}以下 P 可切换检查：`;
    const links=document.createElement('span');links.className='related-points';
    for(const candidate of visibleCandidates){const button=document.createElement('button');button.textContent=`P${candidate.id}`;button.onclick=()=>selectCandidate(candidate);links.append(button);}
    if(!visibleCandidates.length) links.textContent='当前有限候选中没有已确认可见的 P。';$('inspectionText').append(links);
  }
  let drag = null;
  const localPoint = event => { const rect = canvas.getBoundingClientRect(); return [event.clientX - rect.left, event.clientY - rect.top]; };
  canvas.addEventListener('pointerdown', event => { if (event.button !== 0) return; const point = localPoint(event); drag = {point, center: [...state.center], moved: false}; canvas.setPointerCapture(event.pointerId); canvas.classList.add('dragging'); $('mapTooltip').hidden = true; });
  canvas.addEventListener('pointermove', event => {
    const [x, y] = localPoint(event);
    if (drag) { const dx = x - drag.point[0], dy = y - drag.point[1]; if (Math.hypot(dx, dy) > 4) drag.moved = true; if (drag.moved) { state.center = [drag.center[0] - dx / state.scale, drag.center[1] + dy / state.scale]; requestDraw(); } return; }
    if (!state.result) return;
    if (state.mode === 'live') { canvas.style.cursor = 'grab'; $('mapTooltip').hidden = true; return; }
    const candidate = candidateAt(x, y); canvas.style.cursor = candidate ? 'pointer' : 'grab';
    const hit = candidate ? null : cellAt(x, y);
    if (!candidate && !hit) { $('mapTooltip').hidden = true; return; }
    $('mapTooltip').textContent = candidate ? `视点 ${candidate.id} · 点击检查预测视场` : `单元 ${hit.cell.id ?? hit.index} · ${fmt(hit.cell.z, 1)} m · ${hit.cell.known === false || hit.cell.known === 0 ? '未知几何' : `可见机会 ${fmt(layer().opportunity?.[hit.index])}`}`;
    $('mapTooltip').style.left = `${clamp(x + 13, 6, state.width - 220)}px`; $('mapTooltip').style.top = `${clamp(y + 14, 7, state.height - 48)}px`; $('mapTooltip').hidden = false;
  });
  canvas.addEventListener('pointerup', event => { if (!drag) return; const moved = drag.moved; drag = null; canvas.classList.remove('dragging'); if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId); if (!moved && state.result) inspect(...localPoint(event)); });
  canvas.addEventListener('pointercancel', () => { drag = null; canvas.classList.remove('dragging'); });
  canvas.addEventListener('pointerleave', () => { $('mapTooltip').hidden = true; });
  canvas.addEventListener('wheel', event => { event.preventDefault(); zoom(Math.exp(-event.deltaY * .0013), localPoint(event)); }, {passive: false});
  canvas.addEventListener('keydown', event => {
    const moves = {ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1]};
    if (moves[event.key]) { event.preventDefault(); const [x, y] = moves[event.key]; state.center[0] += x * 40 / state.scale; state.center[1] += y * 40 / state.scale; requestDraw(); }
    else if (event.key === '+' || event.key === '=') zoom(1.3); else if (event.key === '-') zoom(1 / 1.3); else if (event.key === '0') fit();
  });
  new ResizeObserver(entries => {
    const rect = entries[0].contentRect; const initial = state.width === 100;
    state.width = rect.width; state.height = rect.height;
    const dpr = Math.min(window.devicePixelRatio || 1, 2.5); canvas.width = Math.round(rect.width * dpr); canvas.height = Math.round(rect.height * dpr); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (initial || !state.result) fit(); else requestDraw();
  }).observe($('mapStage'));
  document.querySelectorAll('[data-mode]').forEach(button => button.onclick = () => setMode(button.dataset.mode));
  document.querySelectorAll('[data-height]').forEach(button => button.onclick = () => {
    if (flightActive() || startingFlight()) return;
    state.preferredHeight = Number(button.dataset.height);
    if (state.result) { const index = state.result.layers.findIndex(entry => Number(entry.height) === state.preferredHeight); if (index >= 0) selectLayer(index); }
    else document.querySelectorAll('[data-height]').forEach(other => { const active = other === button; other.classList.toggle('active', active); other.setAttribute('aria-pressed', String(active)); });
    renderLive();
  });
  for (const id of ['budget', 'cameraOcclusion', 'hfov', 'maxRange', 'spacing', 'cellSize', 'speed', 'clearance']) $(id).addEventListener('change', () => { state.dirty = true; $('settingsNote').textContent = '参数已修改；点击重新计算后生效。'; renderLive(); });
  for (const id of ['yaw', 'pitch']) $(id).addEventListener('input', () => {
    $(`${id}Label`).textContent = `${fmt($(id).value)}°`; setMode('currentView');
    clearTimeout(state.viewTimer); state.viewSequence++; state.view = null; state.rasterCache.delete('dynamic'); renderPose();
    state.viewTimer = setTimeout(requestView, 180); requestDraw();
  });
  workflowSteps.forEach(([label,mode],index)=>{
    const button=document.createElement('button');button.dataset.step=index+1;button.type='button';button.setAttribute('aria-pressed',String(index===0));
    const number=document.createElement('b');number.textContent=String(index+1).padStart(2,'0');button.append(number,document.createTextNode(label));
    button.onclick=()=>{state.workflowStep=index+1;state.selectedLeg=null;state.selectedCandidateSegment=null;$('showSamples').checked=index===1;$('showCandidates').checked=index!==9;setMode(mode);if(index===3&&!state.view&&state.candidate)requestView();};
    $('workflowSteps').append(button);
  });
  for(const id of ['imageOpacity','overlayOpacity'])$(id).oninput=()=>{$(`${id}Label`).textContent=`${$(id).value}%`;requestDraw();};
  for(const id of ['showSamples','showCandidates'])$(id).onchange=()=>{updateLegend();requestDraw();};
  $('mapVariant').onchange=()=>{if(state.mode==='ground')state.groundVariant=$('mapVariant').value;else if(state.mode==='obstacle')state.obstacleVariant=$('mapVariant').value;renderMapAssets();updateLegend();requestDraw();};
  $('opportunitySource').onchange=()=>{state.opportunitySource=$('opportunitySource').value;state.rasterCache.clear();renderWorkflow();requestDraw();};
  $('segmentSource').onchange=()=>{state.segmentSource=$('segmentSource').value;state.selectedLeg=null;state.selectedCandidateSegment=null;renderWorkflow();requestDraw();};
  $('scene').onchange = () => { if (flightActive() || startingFlight()) { $('scene').value = state.scene; return; } state.scene = $('scene').value; loadScene(); };
  $('build').onclick = build; $('zoomIn').onclick = () => zoom(1.3); $('zoomOut').onclick = () => zoom(1 / 1.3); $('fit').onclick = fit;
  $('showView').onclick = () => setMode('currentView'); $('play').onclick = play;
  $('timeline').oninput = () => { stopPlayback(); state.time = numeric($('timeline').value); setMode('route'); updateTimeline(); };
  $('setStart').onclick = () => { if (!state.candidate || flightActive() || startingFlight()) return; state.start = {x: state.candidate.x, y: state.candidate.y}; $('startNote').textContent = `指定起点 (${fmt(state.start.x, 1)}, ${fmt(state.start.y, 1)}) m · 正在重新规划。`; build(); };
  $('export').onclick = () => {
    if (!state.result) return;
    const blob = new Blob([JSON.stringify({...state.result, predictionOnly: true, actualCoverage: null, actualEvidenceIncluded: false, exportedAt: new Date().toISOString()}, null, 2)], {type: 'application/json'});
    const url = URL.createObjectURL(blob), link = document.createElement('a'); link.href = url; link.download = `${state.scene}-coverage-prediction.json`; link.click(); setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
  $('liveConnect').onclick = () => {
    if ($('liveConnect').disabled) return;
    const command = liveConnectionAction(state.live, state.scene, {fresh: liveValidity().fresh});
    if (!command) return;
    // Capture the selected preview before disconnect changes live page state.
    const payload = {id: state.id, layer: state.layerIndex, vehicle: $('liveVehicle').value.trim(), camera: $('liveCamera').value.trim() || '0', port: clamp(numeric($('livePort').value, 41451), 1, 65535)};
    liveCommand(command, payload);
  };
  $('liveStart').onclick = () => {
    if ($('liveStart').disabled) return;
    const settings = liveStartSettings({...liveInputs(), height: layer()?.height ?? state.preferredHeight});
    if (prepareParkedStart(state.live, state.scene, settings.clearance)) {
      Object.assign(settings, {prepareSceneStart: true, scene: state.scene, sessionId: state.live.sessionId});
    }
    liveCommand('start', settings);
  };
  $('liveExecute').onclick = () => {
    if ($('liveExecute').disabled) return;
    try {
      const payload = savedRouteExecutionSettings({id: state.id, result: state.result, layerIndex: state.layerIndex,
        scene: state.scene, live: state.live, pollError: state.liveError, settings: liveInputs()});
      // No build or prediction request is sent here: the selected ID/layer is
      // pinned before the asynchronous command can change the displayed state.
      liveCommand('execute', payload);
    } catch (error) { state.liveCommandError = error.message; toast(error.message); renderLive(); }
  };
  $('liveBudget').addEventListener('input', () => { state.liveBudgetEdited = true; renderLive(); });
  document.querySelectorAll('[data-live-budget]').forEach(button => button.addEventListener('click', () => {
    if (button.disabled || $('liveBudget').disabled) return;
    $('liveBudget').value = button.dataset.liveBudget;
    state.liveBudgetEdited = true;
    renderLive();
  }));
  for (const command of ['pause', 'resume', 'stop', 'disconnect']) $(`live${command[0].toUpperCase()}${command.slice(1)}`).onclick = event => { if (!event.currentTarget.disabled) liveCommand(command); };
  $('liveImage').onerror = () => { if (state.liveImageUrl) clearLiveImage('相机帧解码失败，等待下一帧'); };
  renderLive(); pollLive();
  setInterval(() => { renderLive(); pollLive(); if(state.workflowStep===10)renderWorkflow(); }, 1000);
  setInterval(pollLiveCamera, 2000);
  setMode('ground');
  api('scenes').then(data => {
    const scenes = data.scenes || []; if (!scenes.length) return;
    state.scenes = scenes; $('scene').replaceChildren();
    scenes.forEach(scene => { const id = scene.id || scene.name; $('scene').append(Object.assign(document.createElement('option'), {value: id, textContent: scene.name && scene.name !== id ? `${id} · ${scene.name}` : id})); });
    if (scenes.some(scene => (scene.id || scene.name) === state.scene)) $('scene').value = state.scene;
    else state.scene = $('scene').value;
  }).catch(() => {}).finally(loadScene);
}
