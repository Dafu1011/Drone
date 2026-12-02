import {test} from 'node:test';
import assert from 'node:assert/strict';
import {areaOfIds, previewAt, cellBounds, percentOf, displayCellKnown, nativeMapLayer, nativeCellBounds, liveEvidenceStates, liveSnapshotValidity, liveStopControl, liveLandingMessage, actualGroundCoverage, observationTimestamp, validLivePose, liveStartSettings, liveConnectionAction, reconnectLiveObservation, savedRouteExecutionSettings, opportunityClass, opportunityHistogram, workflowSnapshot, workflowSteps} from './prediction.mjs';
import {activeRunSettings, parkedGroundMessage, prepareParkedStart, predictionBudgetSeconds, savedRouteBudgetNotice} from './prediction.mjs';

test('prediction horizon options and recorded unlimited budgets retain their meaning', () => {
  assert.deepEqual(['1800', '3600', '7200', 'unlimited'].map(predictionBudgetSeconds), [1800, 3600, 7200, null]);
  const result = workflowResult();
  result.options.budget = null;
  Object.assign(result.layers[0].route, {budget: null, budgetRemaining: null, budgetRejectedInsertions: 0});
  const fields = workflowSnapshot({result, step: 9}).fields;
  assert.deepEqual(fields.find(([label]) => label === '时间预算'), ['时间预算', '不限时', '']);
  assert.equal(fields.some(([label]) => label === '剩余预算'), false);
  assert.equal(fields.find(([label]) => label === '初选因超时排除的插入方案')[1], 0);
});

const mapManifest = {scene: 'Scene2', status: 'complete', geometryFingerprint: 'geometry-v1', imageRowOrder: 'north-to-south', bounds: [-10, 20, -4, 24], width: 12, height: 8, resolution: .5, clearance: 3, rasters: {G: {image: 'G.png'}, H: {image: 'H.png'}}, layers: [{heightAboveDatum: 30, image: 'F-30m.png'}]};
const mapResult = {scene: 'Scene2', geometryFingerprint: 'geometry-v1', world: {bounds: [-10, 20, -4, 24]}, options: {clearance: 3}};
test('native map selection rejects wrong scene, changed geometry and reversed images', () => {
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'ground', 30), 'G');
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'obstacle', 30), 'H');
  for (const changes of [{scene: 'Scene1'}, {geometryFingerprint: 'geometry-v2'}, {imageRowOrder: 'south-to-north'}, {bounds: [-11, 20, -4, 24]}]) {
    assert.equal(nativeMapLayer({...mapManifest, ...changes}, mapResult, 'ground', 30), null);
  }
  assert.equal(nativeMapLayer(mapManifest, null, 'ground', 30), null);
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'live', 30), null);
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'opportunity', 30), null);
});
test('native free-space map requires the exact exported height and safety clearance', () => {
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'flyable', 30), 'F-30m');
  assert.equal(nativeMapLayer(mapManifest, mapResult, 'flyable', 50), null);
  assert.equal(nativeMapLayer(mapManifest, {...mapResult, options: {clearance: 5}}, 'flyable', 30), null);
  assert.equal(nativeMapLayer({...mapManifest, clearance: undefined}, mapResult, 'flyable', 30), null);
  assert.equal(nativeMapLayer(mapManifest, {...mapResult, options: {}}, 'flyable', 30), null);
});
test('native ground-domain and relative-height maps require matching exported variants',()=>{
  assert.equal(nativeMapLayer(mapManifest,mapResult,'ground',30,'domain'),null);
  const manifest={...mapManifest,rasters:{...mapManifest.rasters,GDomain:{image:'G-domain.png'},HRelative:{image:'H-relative.png'}}};
  assert.equal(nativeMapLayer(manifest,mapResult,'ground',30,'domain'),'G-domain');
  assert.equal(nativeMapLayer(manifest,mapResult,'obstacle',30,'relative'),'H-relative');
  assert.equal(nativeMapLayer({...manifest,geometryFingerprint:'stale'},mapResult,'obstacle',30,'relative'),null);
});
test('opportunity bins count distinct positions and keep zero separate from unknown with weighted area',()=>{
  const cells=[{known:true,area:1},{known:true,area:2},{known:true,area:3},{known:true,area:4},{known:true,area:5},{known:false,area:6}];
  const bins=opportunityHistogram(cells,[0,1,2,3,17,17]);
  assert.deepEqual(bins.map(b=>b.area),[1,2,3,4,5,6]);
  assert.deepEqual(bins.map(b=>b.count),[1,1,1,1,1,1]);
  assert.equal(opportunityClass(17),'4');assert.equal(opportunityClass(17,false),'unknown');
});
const workflowResult=()=>({scene:'Scene1',targetArea:10,knownTargetArea:6,regionArea:20,effectiveCellSize:2,world:{resolution:1},options:{hfov:120,maxRange:200,budget:60},cells:[{known:true,area:2},{known:true,area:4},{known:false,area:4}],layers:[{height:30,safeArea:15,effectiveSpacing:20,opportunity:[2,1,0],visibleUnion:[0,1],candidates:[{id:0,x:1,y:2,z:30,sampling:'initial',reachableFromStart:true,keySelected:true,keyRank:1,visibleCells:[0,1]},{id:1,x:9,y:9,z:30,sampling:'adaptive-gap',reachableFromStart:false,keySelected:false,visibleCells:[0]}],analysis:{reachableOpportunity:[1,0,0],adaptiveTrials:[{x:9,y:9,accepted:true,candidateId:1,newArea:2,scarceArea:2,reason:'new-visible-ground'},{x:8,y:8,accepted:false,candidateId:null,newArea:0,scarceArea:0,reason:'no-new-or-scarce-coverage'}],keySelection:{selectedIds:[0],ranked:[{candidateId:0,rank:1,marginalArea:6,overlapArea:0,estimatedSeconds:2,score:3,reason:'new-complementary-area'}]},candidateSegments:[{fromCandidate:0,toCandidate:1,distance:12,predictedVisibleArea:6,sampledFrames:3,usedInFinalRoute:false,safeVerified:true}]},route:{budget:60,duration:20,budgetRemaining:40,distance:12,coveredArea:6,visits:1,returnIncluded:true,stopReason:'limited-sampled-candidate-pool',decisionTrace:[{iteration:0,candidateId:0,marginalArea:6,addedSeconds:2,score:3,estimatedDuration:20}],legs:[{fromCandidate:0,toCandidate:0,startTime:0,endTime:20,distance:12,newArea:6,safeVerified:true,isReturn:true,yaw:0,pitch:-45}]}}]});
test('workflow exposes genuine samples, candidate provenance, adaptive and route calculations for stages 1 through 9',()=>{
  const result=workflowResult(),view={pose:{x:1,y:2,yaw:0,pitch:-45},visibleCells:[0],blockedCells:[1],unknownCells:[2],outsideRangeCells:[],outsideFovCells:[]};
  assert.equal(workflowSteps.length,10);
  for(let step=1;step<=9;step++){const data=workflowSnapshot({result,view,step});assert.equal(data.ready,true,`stage ${step}`);assert.ok(data.note.length>0);}
  const f=workflowSnapshot({result,view,step:4}).fields;
  assert.equal(f.find(r=>r[0]==='当前朝向预测可见')[1],2);assert.equal(f.find(r=>r[0]==='该 P 多朝向可见并集')[1],6);
  assert.equal(workflowSnapshot({result,step:6}).rows.length,2);
  const selection=workflowSnapshot({result,step:7});
  assert.ok(selection.columns.includes('往返位置参考 / s'));
  assert.match(selection.note,/起点显示 1 秒不表示 1 秒能观测全部并集/);
  assert.match(selection.note,/不含看完这些朝向所需的转向与停留/);
  assert.equal(workflowSnapshot({result,step:8}).rows[0].leg,0);
  const candidate=workflowSnapshot({result,step:8,segmentSource:'candidates'});
  assert.equal(candidate.rows[0].candidateSegment,0);assert.equal(candidate.rows[0].values[5],'否');
});
test('reachable opportunity differs from global opportunity and missing history stays unavailable',()=>{
  const result=workflowResult();
  assert.equal(workflowSnapshot({result,step:5}).fields[0][1],6);
  assert.equal(workflowSnapshot({result,step:5,opportunitySource:'reachable'}).fields[0][1],2);
  delete result.layers[0].analysis;
  const data=workflowSnapshot({result,step:5,opportunitySource:'reachable'});
  assert.equal(data.ready,false);assert.deepEqual(data.rows,[]);
  assert.equal(workflowSnapshot({result,step:6}).ready,false);
  assert.equal(workflowSnapshot({result,step:7}).ready,false);
});

test('an occlusion-free preview identifies skipped occlusion and shows the checked route area', () => {
  const result = workflowResult();
  result.options = {...result.options, cameraOcclusion: false};
  result.layers[0].route.occlusionCheck = {coveredArea: 2};
  const view = {pose: {x: 1, y: 2, yaw: 0, pitch: -45}, visibleCells: [0], blockedCells: [], unknownCells: []};
  const viewFields = workflowSnapshot({result, view, step: 4}).fields;
  assert.equal(viewFields.find(([label]) => label === '视场内遮挡')[1], '已忽略');
  const routeFields = workflowSnapshot({result, step: 9}).fields;
  assert.deepEqual(routeFields.find(([label]) => label === '同航线计入遮挡后'), ['同航线计入遮挡后', 2, 'm²']);
});

test('route preview never exposes future predicted coverage', () => {
  const route = {duration: 90, frames: [{time: 5, cumulativeVisibleCells: [0]}, {time: 20, cumulativeVisibleCells: [0, 2]}, {time: 90, cumulativeVisibleCells: [0, 1, 2]}]};
  assert.deepEqual(previewAt(route, 0).visibleCells, []);
  assert.deepEqual(previewAt(route, 19.9).visibleCells, [0]);
  assert.deepEqual(previewAt(route, 20).visibleCells, [0, 2]);
  assert.deepEqual(previewAt(route, 90).visibleCells, [0, 1, 2]);
});
test('incremental frame fallback accumulates only the elapsed frames', () => {
  const route = {frames: [{time: 1, visibleCells: [0, 1]}, {time: 3, visibleCells: [1, 2]}]};
  assert.deepEqual(previewAt(route, 2).visibleCells, [0, 1]);
  assert.deepEqual(previewAt(route, 3).visibleCells, [0, 1, 2]);
});
test('preview area deduplicates cell identities and respects unequal cell areas', () => {
  assert.equal(areaOfIds([{area: 4}, {area: 2}], [0, 0, 1, 99]), 6);
  assert.equal(percentOf(6, 12), 50);
  assert.equal(percentOf(6, 0), 0);
});
test('aggregated cells use provided bounds rather than native display resolution', () => {
  assert.deepEqual(cellBounds({x: 10, y: 20, area: 50, bounds: [5, 17.5, 15, 22.5]}), [5, 17.5, 15, 22.5]);
  assert.deepEqual(cellBounds({x: 10, y: 20, area: 16}), [8, 18, 12, 22]);
});
test('known obstacle tops can retain flyable airspace above uncertain ground', () => {
  const grid = {known: [0, 1, 0], obstacleKnown: [1, 0, 0], ground: [null, 0, null], surface: [12, null, null]};
  assert.equal(displayCellKnown(grid, 0, 'ground'), false);
  assert.equal(displayCellKnown(grid, 0, 'obstacle'), true);
  assert.equal(displayCellKnown(grid, 0, 'flyable'), true);
  assert.equal(displayCellKnown(grid, 1, 'flyable'), false);
  assert.equal(displayCellKnown(grid, 2, 'obstacle'), false);
});
test('legacy display grids use finite obstacle heights, never null as zero', () => {
  const grid = {known: [0, 0], surface: [12, null]};
  assert.equal(displayCellKnown(grid, 0, 'flyable'), true);
  assert.equal(displayCellKnown(grid, 1, 'flyable'), false);
});

const nativeGrid = {bounds: [-10, 20, -4, 24], resolution: 2, width: 3, height: 2};
const makeLive = () => ({
  sessionId: 'current-session', connected: true, scene: 'Scene1', status: 'readonly', timestamp: 1730000000000,
  vehiclePose: {x: -9, y: 21, z: 12.5}, cameraPose: {x: -9, y: 21, z: 12.2, pitch: -70},
  cameraSettings: {hfov: 83, width: 960, height: 540},
  evidence: {sessionId: 'current-session', grid: nativeGrid, states: [1, 6, 4, 1, 3, 2], seenCells: [5], blockedCells: [4, 5], blueCells: [1], metrics: {coveredArea: 4, targetArea: 16, knownGroundArea: 12, remainingArea: 12, frames: 1}},
});
test('actual native cell IDs map to native resolution and south-to-north rows', () => {
  assert.deepEqual(nativeCellBounds(nativeGrid, 0), [-10, 20, -8, 22]);
  assert.deepEqual(nativeCellBounds(nativeGrid, 5), [-6, 22, -4, 24]);
  assert.equal(nativeCellBounds(nativeGrid, 6), null);
  assert.equal(nativeCellBounds(nativeGrid, -1), null);
  assert.equal(nativeCellBounds(nativeGrid, 1.5), null);
  // Coarse prediction cell identities and bounds must never remap these IDs.
  assert.notDeepEqual(cellBounds({bounds: [-10, 20, -4, 24]}), nativeCellBounds(nativeGrid, 5));
});
test('accepted actual evidence retains green history and current yellow independently', () => {
  const snapshot = makeLive();
  snapshot.evidence.seenCells.push(99, -1, 1.5);
  const actual = liveEvidenceStates(snapshot.evidence);
  assert.deepEqual([...actual.states], [1, 6, 4, 1, 3, 2]);
  assert.equal(actual.seen.has(5), true);
  assert.equal(actual.blocked.has(5), true);
  assert.deepEqual([...actual.seen], [5]);
  assert.equal(actual.states[1], 6, 'upper evidence must not become confirmed ground');
});
test('quality-limited depth is purple only for otherwise unconfirmed ground and cannot erase green or replace unknown, upper or blocked states',()=>{
  const evidence=makeLive().evidence;
  evidence.qualityLimitedCells=[0,1,2,3,4,5,99,-1];
  const actual=liveEvidenceStates(evidence);
  assert.deepEqual([...actual.states],[5,6,4,5,3,2]);
  assert.equal(actual.quality.has(5),true);assert.equal(actual.seen.has(5),true);
  assert.equal(actual.quality.has(99),false);
  evidence.states[0]=0;assert.equal(liveEvidenceStates(evidence).states[0],0);
});
test('stage 10 uses valid actual evidence, flags camera differences and never treats missing historical quality as zero',()=>{
  const live=makeLive(),result=workflowResult(),now=live.timestamp+1000;
  const data=workflowSnapshot({result,live,step:10,now});
  assert.equal(data.ready,true);assert.equal(data.source,'当前相机实测');assert.match(data.note,/FoV 与预测不同/);
  assert.equal(data.fields.find(f=>f[0]==='当前质量不足')[1],'旧记录未统计');
  assert.equal(workflowSnapshot({result,live:{...live,scene:'Scene2'},step:10,now}).ready,false);
  assert.equal(workflowSnapshot({result,live,step:10,now:now+10000}).fields.length,0);
  const ended={...live,status:'complete',connected:false,landing:{groundContact:true,disarmed:true,apiControl:false}};
  const history=workflowSnapshot({result,live:ended,step:10,now:now+10000});assert.equal(history.ready,true);assert.equal(history.source,'历史仿真实测');
});
test('stale, missing, mismatched-scene and prior-session evidence cannot be rendered as actual', () => {
  const live = makeLive(), now = live.timestamp + 1000;
  assert.equal(liveSnapshotValidity(live, 'Scene1', now).valid, true);
  assert.equal(liveSnapshotValidity(live, 'Scene2', now).valid, false);
  assert.equal(liveSnapshotValidity(live, 'Scene1', now + 6000).valid, false);
  assert.equal(liveSnapshotValidity({...live, timestamp: null}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...live, sessionId: 'new-session'}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...live, connected: false}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...live, cameraPose: null}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...live, cameraSettings: {...live.cameraSettings, hfov: 0}}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...live, evidence: {...live.evidence, metrics: {frames: 0}}}, 'Scene1', now).valid, false);
});
test('actual coverage keeps native candidate-ground denominator and remains independent of preview height or replay', () => {
  const live = makeLive(), before = structuredClone(live);
  for (const height of [20, 30, 50]) {
    const predicted = {height, duration: 30, frames: [{time: 30, cumulativeVisibleCells: [0, 1, 2, 3, 4, 5]}]};
    assert.deepEqual(previewAt(predicted, 0).visibleCells, []);
    assert.equal(previewAt(predicted, 30).visibleCells.length, 6);
    assert.equal(actualGroundCoverage(live), 25);
    assert.equal(live.cameraPose.z, 12.2);
    assert.equal(live.cameraSettings.hfov, 83);
  }
  assert.deepEqual(live, before);
  assert.equal(actualGroundCoverage({...live, evidence: {metrics: {coveredArea: 4, targetArea: 0}}}), null);
});
test('live timestamp accepts actual capture units but missing pose coordinates are invalid', () => {
  assert.equal(observationTimestamp({timestamp: 1730000000}), 1730000000000);
  assert.equal(observationTimestamp({timestamp: '2024-10-27T03:33:20Z'}), 1730000000000);
  assert.equal(Number.isNaN(observationTimestamp({timestamp: null})), true);
  assert.equal(validLivePose({x: 0, y: 0, z: 0}), true);
  assert.equal(validLivePose({x: 0, y: 0, z: null}), false);
  assert.equal(validLivePose({x: 0, y: 0, z: '30'}), false);
});
test('confirmed ended missions retain historical evidence without treating it as a fresh live frame', () => {
  const live = makeLive();
  const completed = {...live, status: 'complete', flightActive: false, landing: {groundContact: true, disarmed: true, apiControl: false}};
  const now = live.timestamp + 3600000;
  const final = liveSnapshotValidity(completed, 'Scene1', now);
  assert.equal(final.valid, true);
  assert.equal(final.historical, true);
  assert.equal(final.fresh, false);
  assert.equal(liveSnapshotValidity({...completed, status: 'disconnected', connected: false}, 'Scene1', now).valid, true);
  assert.equal(liveSnapshotValidity({...completed, landing: {confirmed: true}}, 'Scene1', now).valid, true);
  assert.equal(liveSnapshotValidity(completed, 'Scene2', now).valid, false);
  assert.equal(liveSnapshotValidity({...completed, sessionId: 'different-session'}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...completed, landing: {confirmed: false}}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...completed, status: 'landing_failed', flightActive: true}, 'Scene1', now).valid, false);
  assert.equal(liveSnapshotValidity({...completed, status: 'running', flightActive: true}, 'Scene1', now).valid, false);
});
test('landing preserves the final coverage separately from the RGB feed and sensor pose', () => {
  const live = makeLive(), now = live.timestamp + 3600000;
  const landing = {...live, flightActive: true, status: 'landing', landingStartedAt: 114,
    sensorTimestamp: live.timestamp / 1000, rgbTimestamp: live.timestamp / 1000, rgbFrameStamp: 16};
  const waiting = liveSnapshotValidity(landing, 'Scene1', now);
  assert.equal(waiting.valid, true);
  assert.equal(waiting.frozen, true);
  assert.equal(waiting.historical, false);
  assert.equal(waiting.fresh, false);
  assert.equal(waiting.rgbFresh, false);
  assert.equal(waiting.poseFresh, false);
  const failed = {...landing, status: 'landing_failed', observation: {accepted: false, reason: 'mission evidence finalized'},
    sensorTimestamp: now / 1000, rgbTimestamp: now / 1000, rgbFrameStamp: 17};
  const current = liveSnapshotValidity(failed, 'Scene1', now);
  assert.equal(current.poseFresh, true);
  assert.equal(current.rgbFresh, true);
  assert.equal(current.fresh, false);
  assert.equal(current.valid, true);
  assert.equal(workflowSnapshot({result: workflowResult(), live: failed, step: 10, now}).source, '降落前末帧实测');
  assert.equal(liveSnapshotValidity({...failed, rgbTimestamp: null}, 'Scene1', now).rgbFresh, false);
  assert.equal(liveSnapshotValidity({...failed, rgbFrameStamp: null}, 'Scene1', now).rgbFresh, false);
  assert.equal(liveSnapshotValidity(failed, 'Scene2', now).rgbFresh, false);
  assert.equal(liveSnapshotValidity(failed, 'Scene1', now + 6001).rgbFresh, false);
  assert.equal(liveSnapshotValidity({...failed, sessionId: 'another'}, 'Scene1', now).valid, false);
  const verifying = {...failed, status: 'ownership_unconfirmed', flightActive: false};
  assert.equal(liveSnapshotValidity(verifying, 'Scene1', now).frozen, true);
  assert.equal(liveSnapshotValidity({...verifying, landingStartedAt: null, observation: null}, 'Scene1', now).frozen, false);
});
test('the stop control allows one stop and an owned landing retry', () => {
  assert.equal(liveStopControl({status:'readonly'}, 'execute').disabled, false);
  const flying = {status: 'running', flightActive: true};
  assert.equal(liveStopControl(flying).disabled, false);
  assert.equal(liveStopControl(flying, 'stop').disabled, true);
  for (const status of ['returning', 'landing']) assert.equal(liveStopControl({...flying, status}).disabled, true);
  const failed = {...flying, status: 'landing_failed', landingRetryMode: 'landing'};
  assert.deepEqual(liveStopControl(failed), {label: '重试降落', disabled: false});
  assert.deepEqual(liveStopControl({...failed, landingRetryMode: undefined}), {label: '重试返航降落', disabled: false});
  assert.equal(liveStopControl({...failed, flightActive: false}).disabled, true);
  assert.equal(liveStopControl({...failed, commandPending: 'stop'}).disabled, true);
  assert.equal(liveStopControl({status:'complete'}).disabled, true);
  const verifying = {status: 'ownership_unconfirmed', flightActive: false};
  assert.deepEqual(liveStopControl(verifying), {label: '重新核实控制权', disabled: false});
  assert.equal(liveStopControl({...verifying, commandPending: 'stop'}).disabled, true);
});
test('landing details retain the execution error, stage and independent contact failure', () => {
  const live = {status: 'landing', flightActive: true, executionError: 'Camera orientation did not settle',
    landingProgress: '正在测量地面', error: 'Camera orientation did not settle'};
  const message = liveLandingMessage(live);
  assert.match(message, /航线执行异常：Camera orientation did not settle/);
  assert.match(message, /降落进度：正在测量地面/);
  assert.equal(message.indexOf(live.executionError), message.lastIndexOf(live.executionError));
  const failed = liveLandingMessage({...live, status: 'landing_failed', landingRetryMode: 'landing', returnError: 'No safe return corridor',
    landing: {error: 'Ground contact was not confirmed; hover retained'}});
  assert.match(failed, /航线执行异常：Camera orientation did not settle/);
  assert.match(failed, /返航异常：No safe return corridor/);
  assert.match(failed, /未确认接地/);
  assert.match(failed, /重试降落/);
  assert.match(failed, /上次降落进度/);
  assert.match(liveLandingMessage({status: 'returning', stopReason: 'user-stop'}), /已收到停止指令/);
  assert.match(liveLandingMessage({status: 'ownership_unconfirmed', flightActive: false}), /重新核实控制权/);
  assert.match(liveLandingMessage({...live, status: 'landing_failed'}), /重试返航降落/);
  const repeated = liveLandingMessage({...live, returnError: live.executionError, landing: {error: live.executionError}});
  assert.equal(repeated.indexOf(live.executionError), repeated.lastIndexOf(live.executionError));
  assert.match(liveLandingMessage({...live, status: 'complete', returnError: 'return failed'}), /返航异常：return failed/);
});
test('explicit flight clearance preserves the 3 m default and passes an allowed fractional setting', () => {
  assert.equal(liveStartSettings().clearance, 3);
  assert.deepEqual(liveStartSettings({budget: '120', height: 30, speed: '2', clearance: '2.5', maxAltitude: '60'}), {budget: 120, height: 30, speed: 2, clearance: 2.5, maxAltitude: 60});
  assert.equal(liveStartSettings({clearance: 0}).clearance, 1);
  assert.equal(liveStartSettings({clearance: 9}).clearance, 6);
  assert.equal(liveStartSettings({clearance: 'invalid'}).clearance, 3);
  assert.equal(liveStartSettings({clearance: ''}).clearance, 3);
});

test('finished or stale observation can reconnect while active flight never can', () => {
  const live = makeLive();
  assert.equal(liveConnectionAction(null, 'Scene1'), 'connect');
  assert.equal(liveConnectionAction(live, 'Scene1'), null);
  assert.equal(liveConnectionAction(live, 'Scene1', {fresh: false}), 'reconnect');
  assert.equal(liveConnectionAction(live, 'Scene2'), 'reconnect');
  assert.equal(liveConnectionAction({...live, status: 'complete'}, 'Scene1'), 'reconnect');
  assert.equal(liveConnectionAction({...live, status: 'error'}, 'Scene1'), 'reconnect');
  assert.equal(liveConnectionAction({...live, status: 'disconnected', connected: false, workerActive: false}, 'Scene1'), 'connect');
  for (const status of ['connecting', 'preflight', 'starting', 'running', 'planning', 'paused', 'returning', 'landing', 'landing_failed', 'ownership_unconfirmed']) {
    assert.equal(liveConnectionAction({...live, status}, 'Scene1'), null, status);
  }
  assert.equal(liveConnectionAction({...live, status: 'complete', flightActive: true}, 'Scene1'), null);
  assert.equal(liveConnectionAction({...live, status: 'complete', commandPending: 'start'}, 'Scene1'), null);
});

test('a parked obstacle allows verified ground setup at every height and reconnect only opens a camera', async () => {
  const groundWarning = {clearance: 3, bodyHeight: .344, groundHeight: .188, obstacleUpper: 20, obstacleConflict: true};
  const live = {...makeLive(), status: 'readonly', groundWarning}, result = savedPreview();
  result.layers = [20, 30, 50].map(height => ({...result.layers[1], height}));
  const args = {id: result.id, result, scene: 'Scene1', now: live.timestamp + 1000};
  function assertBlocked(snapshot) {
    for (const layerIndex of [0, 1, 2])
      assert.throws(() => savedRouteExecutionSettings({...args, live: snapshot, layerIndex}), /障碍上界为 20.00 米/);
  }
  assertBlocked(live);
  const olderServer = {...live, vehicleLanded: true, insideScene: true};
  assert.equal(prepareParkedStart(olderServer, 'Scene1', 3), false);
  assertBlocked(olderServer);
  const landed = {...olderServer, parkedSetupAvailable: true};
  for (const layerIndex of [0, 1, 2]) {
    assert.equal(savedRouteExecutionSettings({...args, live: landed, layerIndex}).prepareSceneStart, true);
  }
  for (const fields of [{parkedSetupAvailable: false}, {vehicleLanded: false}, {insideScene: false}, {connected: false}, {commandPending: 'stop'},
    {controlAcquisitionPending: true}, {controllerAvailable: false}, {externalControllerActive: true}]) {
    assert.equal(prepareParkedStart({...landed, ...fields}, 'Scene1', 3), false);
  }
  assert.equal(liveConnectionAction(live, 'Scene1'), 'reconnect');
  const calls = [];
  const next = await reconnectLiveObservation({scene: 'Scene1', payload: {id: result.id, layer: 2},
    request: async path => {
      calls.push(path);
      if (path === 'live/state') return live;
      if (path === 'live/disconnect') return {...live, status: 'disconnected', connected: false, workerActive: false};
      if (path === 'live/connect') return {...live, sessionId: 'new-camera'};
      assert.fail(path);
    }});
  assert.deepEqual(calls, ['live/state', 'live/disconnect', 'live/connect']);
  assertBlocked(next);
  assert.match(parkedGroundMessage(live, 'Scene1', ''), /障碍上界为 20.00 米/);
  assert.equal(parkedGroundMessage(live, 'Scene2'), '');
  assert.equal(parkedGroundMessage(live, 'Scene1', 1), '');
});

test('an AirSim observation timeout permits reconnect and blocks flight even if the previous frame is recent', () => {
  const live = {...makeLive(), error: 'Request timed out'};
  assert.equal(liveConnectionAction(live, 'Scene1'), 'reconnect');
  const result = savedPreview();
  assert.throws(() => savedRouteExecutionSettings({id: result.id, result, layerIndex: 1, scene: 'Scene1',
    live, now: live.timestamp + 100}), /观测请求超时/);
});

test('a late ground refusal keeps its reason and waits for final camera cleanup', () => {
  const terminal = {...makeLive(), status: 'error', connected: false, workerActive: true,
    takeoffRefusal: {message: '机体高度与地面不符。'}};
  assert.match(parkedGroundMessage(terminal, 'Scene1'), /上次航线未起飞/);
  assert.equal(liveConnectionAction(terminal, 'Scene1'), null);
  assert.equal(liveConnectionAction({...terminal, workerActive: false}, 'Scene1'), 'connect');
  const previous = {...makeLive(), status: 'error', error: '起飞前地面校验未通过。机体高度 0.34 米。'};
  assert.match(parkedGroundMessage(previous, 'Scene1'), /上次航线未起飞/);
  assert.equal(parkedGroundMessage({...previous, error: 'camera timed out'}, 'Scene1'), '');
});

test('explicit reconnect waits for old worker shutdown and preserves captured connection settings', async () => {
  const calls = [], snapshot = {...makeLive(), status: 'complete', workerActive: true};
  const payload = {id: 'selected-preview', layer: 2, camera: '0', port: 41451};
  let polls = 0, time = 0;
  const result = await reconnectLiveObservation({payload, scene: 'Scene1', now: () => time,
    wait: async ms => {time += ms;}, onSnapshot: () => {payload.id = 'later-page-state';},
    request: async (path, data) => {
      calls.push([path, data]);
      if (path === 'live/disconnect') return {...snapshot, commandPending: 'disconnect'};
      if (path === 'live/connect') return {status: 'connecting', sessionId: 'new-session'};
      polls++;
      if (polls === 1) return snapshot;
      // Status alone is insufficient: the old worker may not have exited yet.
      return {...snapshot, status: 'disconnected', connected: false, workerActive: polls < 3};
    },
  });
  assert.equal(result.sessionId, 'new-session');
  assert.deepEqual(calls.map(([path]) => path), ['live/state', 'live/disconnect', 'live/state', 'live/state', 'live/connect']);
  assert.deepEqual(calls[1][1], {observationOnly: true, sessionId: 'current-session'});
  assert.deepEqual(calls.at(-1)[1], {id: 'selected-preview', layer: 2, camera: '0', port: 41451});
});

test('reconnect never sends disconnect or start when another flight is already active', async () => {
  const calls = [];
  await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1',
    request: async path => {calls.push(path); return {...makeLive(), status: 'starting', flightActive: true};},
  }), /正在运行/);
  assert.deepEqual(calls, ['live/state']);
});

test('a confirmed landing reports the closed camera and historical planning timeout separately', () => {
  const end = {...makeLive(), status: 'complete', connected: false, workerActive: false, flightActive: false,
    landing: {groundContact: true, disarmed: true, apiControl: false}, executionError: 'Prediction planning exceeded its bounded time allowance'};
  assert.match(liveLandingMessage(end), /API 控制权.*相机已断开.*历史实测.*上次飞行因重规划超时/);
  assert.match(liveLandingMessage({...end, workerActive: true}), /正在保存历史实测/);
  assert.match(liveLandingMessage({...end, connected: true, workerActive: true}), /只读相机会话仍在连接/);
  assert.equal(liveConnectionAction(end, 'Scene1'), 'connect');
  assert.equal(liveConnectionAction({...end, workerActive: true}, 'Scene1'), null);
  assert.equal(liveConnectionAction({...end, controlAcquisitionPending: true}, 'Scene1'), null);
});

test('an interrupted route and a confirmed landing report distinct outcomes after collision alarms', () => {
  const alarm = 'AirSim collision detected';
  const end = {...makeLive(), status: 'complete', connected: false, workerActive: false, flightActive: false,
    stopReason: 'execution-error', executionError: alarm, returnError: alarm,
    routeExecution: {status: 'interrupted', completedFrames: 33, totalFrames: 107},
    landing: {groundContact: true, disarmed: true, apiControl: false}};
  assert.match(liveLandingMessage(end), /航线中断，已完成 33\/107 个执行帧。.*执行和返航阶段均收到碰撞报警。.*已确认接地、停桨并释放 API 控制权。.*相机已断开/);

  const returnOnly = {...end, stopReason: 'saved-route-complete', routeExecution: {status: 'completed'}};
  assert.match(liveLandingMessage(returnOnly), /返航阶段收到碰撞报警/);
  assert.doesNotMatch(liveLandingMessage(returnOnly), /航线中断|执行和返航阶段/);
  const stopped = {...end, stopReason: 'user-stop', executionError: null, returnError: null};
  assert.match(liveLandingMessage(stopped), /航线已按指令停止/);
  assert.doesNotMatch(liveLandingMessage(stopped), /碰撞|航线中断/);
  const stillFlying = {...end, status: 'landing_failed', connected: true, flightActive: true,
    landingRetryMode: 'landing', landing: {confirmed: false, error: 'Ground contact was not confirmed; hover retained'}};
  assert.match(liveLandingMessage(stillFlying), /未确认接地/);
  assert.doesNotMatch(liveLandingMessage(stillFlying), /已确认接地|已断开|已释放/);
  assert.doesNotMatch(liveLandingMessage({...end, routeExecution: {status: 'interrupted'}}), /undefined|NaN|个执行帧/);
});

test('a reconnect racing automatic archive completion waits without issuing a duplicate disconnect', async () => {
  const end = {...makeLive(), status: 'complete', connected: false, flightActive: false};
  const calls = [];
  const result = await reconnectLiveObservation({scene: 'Scene1', payload: {id: 'preview'},
    wait: async () => {}, request: async path => {
      calls.push(path);
      if (path === 'live/state') return {...end, workerActive: calls.length === 1};
      assert.equal(path, 'live/connect');
      return {sessionId: 'next-observation'};
    }});
  assert.equal(result.sessionId, 'next-observation');
  assert.deepEqual(calls, ['live/state', 'live/state', 'live/connect']);
});

test('reconnect aborts on guarded disconnect rejection or a changed session', async () => {
  const complete = {...makeLive(), status: 'complete', workerActive: true}, calls = [];
  await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1',
    request: async path => {
      calls.push(path);
      if (path === 'live/state') return complete;
      throw new Error('Another command already started');
    },
  }), /Another command/);
  assert.deepEqual(calls, ['live/state', 'live/disconnect', 'live/state']);
  calls.length = 0;
  await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1', wait: async () => {},
    request: async path => {
      calls.push(path);
      return path === 'live/state' && calls.length === 1 ? complete : {...complete, sessionId: 'changed'};
    },
  }), /会话状态已变化/);
  assert.deepEqual(calls, ['live/state', 'live/disconnect']);
});

test('reconnect recovers a disconnect race only after confirming the same session fully stopped', async () => {
  const complete = {...makeLive(), status: 'complete', workerActive: true};
  const stopped = {...complete, status: 'disconnected', connected: false, workerActive: false, flightActive: false};
  const calls = [];
  let polls = 0;
  const result = await reconnectLiveObservation({payload: {id: 'preview', layer: 1}, scene: 'Scene1',
    request: async (path, payload) => {
      calls.push([path, payload]);
      if (path === 'live/state') return ++polls === 1 ? complete : stopped;
      if (path === 'live/disconnect') throw new Error('Connect the exploration session first');
      if (path === 'live/connect') return {sessionId: 'new-session', status: 'connecting'};
      assert.fail(`Unexpected command: ${path}`);
    },
  });
  assert.equal(result.sessionId, 'new-session');
  assert.deepEqual(calls.map(([path]) => path), ['live/state', 'live/disconnect', 'live/state', 'live/connect']);
  assert.deepEqual(calls.at(-1)[1], {id: 'preview', layer: 1});
});

test('disconnect failure cannot reconnect over changed, active or incompletely stopped sessions', async () => {
  const complete = {...makeLive(), status: 'complete', workerActive: true};
  const stopped = {...complete, status: 'disconnected', connected: false, workerActive: false, flightActive: false};
  for (const changes of [{sessionId: 'different-session'}, {flightActive: true}, {connected: true},
    {workerActive: true}, {commandPending: 'start'}, {commandPending: 'disconnect'}, {status: 'error'}]) {
    const calls = [];
    let polls = 0;
    await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1',
      request: async path => {
        calls.push(path);
        if (path === 'live/state') return ++polls === 1 ? complete : {...stopped, ...changes};
        throw new Error('Connect the exploration session first');
      },
    }), /Connect the exploration session first/, JSON.stringify(changes));
    assert.deepEqual(calls, ['live/state', 'live/disconnect', 'live/state']);
  }
});

test('a completed disconnect response still validates session identity and flight state', async () => {
  const complete = {...makeLive(), status: 'complete', workerActive: true};
  for (const changes of [{sessionId: 'different-session'}, {flightActive: true}, {commandPending: 'start'}]) {
    const calls = [];
    await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1',
      request: async path => {
        calls.push(path);
        return path === 'live/state' ? complete : {...complete, status: 'disconnected', connected: false,
          workerActive: false, flightActive: false, ...changes};
      },
    }), /会话状态已变化/);
    assert.deepEqual(calls, ['live/state', 'live/disconnect']);
  }
});

test('reconnect has a bounded wait and never connects over a lingering old worker', async () => {
  const calls = [], complete = {...makeLive(), status: 'complete', workerActive: true};
  let time = 0;
  await assert.rejects(reconnectLiveObservation({payload: {id: 'preview'}, scene: 'Scene1', timeoutMs: 300,
    now: () => time, wait: async ms => {time += ms;},
    request: async path => {calls.push(path); return complete;},
  }), /尚未断开/);
  assert.ok(time >= 300);
  assert.ok(!calls.includes('live/connect'));
  assert.ok(!calls.includes('live/start'));
  assert.ok(!calls.includes('live/stop'));
});

const savedPreview = () => ({id: 'visible-preview', scene: 'Scene1', options: {speed: 5, budget: 300},
  layers: [{height: 20, route: {frames: [{kind: 'start'}, {kind: 'observe'}]}},
    {height: 30, route: {frames: [{kind: 'start'}, {kind: 'transit'}, {kind: 'observe'}, {kind: 'return'}]}}]});

test('the last rejected budget stays attached to its submission while the pilot edits the next one', () => {
  const settings = {budget: 180, speed: 2, clearance: 3, maxAltitude: 60};
  const live = {scene: 'Scene3', status: 'error', budget: 180, settings, executionMode: 'saved-route',
    error: 'Saved purple route needs at least 1316.0 s including execution and return reserve; configured budget is 180.0 s',
    routeExecution: {sourceId: 'scene3-preview', sourceLayer: 1, requiredBudget: 1316}};
  const selection = {id: 'scene3-preview', scene: 'Scene3', layerIndex: 1, settings: {...settings, budget: '1200'}};
  const notice = savedRouteBudgetNotice(live, selection);
  assert.match(notice, /上次.*提交预算 180 秒.*1316 秒.*当前选择 1200 秒.*还差 116 秒/);
  for (const budget of ['1316', '1800']) {
    assert.match(savedRouteBudgetNotice(live, {...selection, settings: {...settings, budget}}), /已达到上次估算的最低预算.*重新核算/);
  }
  assert.match(savedRouteBudgetNotice(live, {...selection, settings: {...settings, budget: ''}}), /请输入/);
  for (const changed of [{scene: 'Scene4'}, {id: 'another-preview'}, {layerIndex: 0}, {settings: {...settings, speed: '3'}}]) {
    assert.match(savedRouteBudgetNotice(live, {...selection, ...changed}), /参数已变化/);
    assert.doesNotMatch(savedRouteBudgetNotice(live, {...selection, ...changed}), /还差|已达到/);
  }
  assert.equal(savedRouteBudgetNotice({...live, error: 'Ground contact was not confirmed'}, selection), '');
  assert.equal(savedRouteBudgetNotice({...live, routeExecution: null}, selection), '');
  assert.equal(live.budget, 180);
});

test('queued starts and early preflight snapshots cannot copy the previous run budget into the form', () => {
  const last = {runId: 'old', status: 'error', preflight: {actualStart: {}}, settings: {budget: 180}};
  assert.equal(activeRunSettings({...last, commandPending: 'start'}), null);
  const early = {...last, runId: 'new', status: 'preflight', preflight: null};
  assert.equal(activeRunSettings(early), null);
  const ready = {...early, preflight: {actualStart: {}}, settings: {budget: 1200}};
  assert.equal(activeRunSettings(ready).budget, 1200);
  assert.equal(activeRunSettings({...ready, status: 'running'}).budget, 1200);
  assert.equal(activeRunSettings({...ready, status: 'complete'}), null);
});

test('saved route execution pins the visible preview and layer while using actual execution settings', () => {
  const live = makeLive(), result = savedPreview(), args = {id: result.id, result, layerIndex: 1, scene: 'Scene1', live, now: live.timestamp + 1000,
    settings: {budget: 600, speed: 2, clearance: 2.5, maxAltitude: 60, height: 50}};
  const payload = savedRouteExecutionSettings(args);
  assert.deepEqual(payload, {id: 'visible-preview', layer: 1, scene: 'Scene1', sessionId: 'current-session', budget: 600, speed: 2, height: 30, clearance: 2.5, maxAltitude: 60});
  result.id = 'new-page-preview';
  result.layers[1].height = 50;
  assert.equal(payload.id, 'visible-preview');
  assert.equal(payload.height, 30);
  assert.equal(payload.speed, 2, 'the preview speed of 5 m/s must not be executed');
});

test('without a parked-ground warning only an explicitly out-of-scene pose requests saved-route setup', () => {
  const live = makeLive(), result = savedPreview();
  const args = {id: result.id, result, layerIndex: 1, scene: live.scene, now: live.timestamp + 100};
  const execute = changes => savedRouteExecutionSettings({...args, live: {...live, ...changes}});
  assert.equal(execute({insideScene: false}).prepareSceneStart, true);
  for (const insideScene of [true, null, undefined]) {
    assert.ok(!Object.hasOwn(execute({insideScene}), 'prepareSceneStart'));
  }
  assert.ok(!Object.hasOwn(liveStartSettings({prepareSceneStart: true}), 'prepareSceneStart'));
  assert.throws(() => execute({insideScene: false, externalControllerActive: true}), /其他指令/);
  assert.throws(() => execute({insideScene: false, scene: 'Scene2'}), /真实相机/);
});

test('fresh out-of-scene camera with no usable depth permits ground setup without crediting a single observation', () => {
  const result = savedPreview(), sample = makeLive(), now = sample.timestamp;
  const live = {...sample, insideScene: false, timestamp: null, sensorTimestamp: now / 1000,
    observation: {accepted: false, reason: 'DepthPlanar frame has no valid finite samples'},
    evidence: {...sample.evidence, stamp: null, metrics: {frames: 0}}};
  const args = {id: result.id, result, layerIndex: 1, scene: live.scene, live, now};
  const validity = liveSnapshotValidity(live, live.scene, now);
  assert.equal(validity.sensorWithoutDepth, true);
  assert.match(validity.reason, /相机在更新.*没有有效深度/);
  assert.equal(validity.fresh, false);
  assert.equal(validity.valid, false);
  assert.equal(savedRouteExecutionSettings(args).prepareSceneStart, true);
  assert.throws(() => savedRouteExecutionSettings({...args, pollError: '实时状态不可用'}), /实时状态不可用/);
  assert.throws(() => savedRouteExecutionSettings({...args, now: now + 6001}), /真实相机/);
  assert.match(liveSnapshotValidity(live, live.scene, now + 6001).reason, /观测已过期/);
  for (const fields of [
    {insideScene: true}, {insideScene: null}, {status: 'error'}, {connected: false}, {sessionId: ''},
    {scene: 'Scene2'}, {status: 'complete'}, {status: 'disconnected'}, {evidence: {...live.evidence, sessionId: 'prior'}},
    {vehiclePose: null}, {cameraPose: null}, {cameraSettings: {}}, {sensorTimestamp: null}, {sensorTimestamp: (now+3000)/1000},
    {observation: {accepted: false, reason: 'Duplicate or regressing frame timestamp'}},
    {flightActive: true}, {commandPending: 'start'}, {externalControllerActive: true}, {controllerAvailable: false}
  ]) {
    assert.throws(() => savedRouteExecutionSettings({...args, live: {...live, ...fields}}), undefined, JSON.stringify(fields));
  }
});

test('saved route cannot execute a changed preview, empty route, different scene or external controller', () => {
  const live = makeLive(), result = savedPreview(), args = {id: result.id, result, layerIndex: 1, scene: 'Scene1', live, now: live.timestamp + 1000};
  assert.throws(() => savedRouteExecutionSettings({...args, live: {...live, status: 'ownership_unconfirmed', flightActive: false}}), /不能启动第二条航线/);
  assert.throws(() => savedRouteExecutionSettings({...args, id: 'stale-preview'}), /预测记录已变化/);
  assert.throws(() => savedRouteExecutionSettings({...args, scene: 'Scene2'}), /预测记录已变化/);
  assert.throws(() => savedRouteExecutionSettings({...args, layerIndex: 2}), /高度层/);
  assert.throws(() => savedRouteExecutionSettings({...args, result: {...result, layers: [{height: 20, route: {frames: [{kind: 'start'}, {kind: 'complete'}]}}]}, layerIndex: 0}), /没有可执行/);
  assert.throws(() => savedRouteExecutionSettings({...args, live: {...live, scene: 'Scene2'}}), /真实相机/);
  for (const change of [{flightActive: true}, {status: 'preflight'}, {status: 'starting'}, {commandPending: 'execute'}, {externalControllerActive: true}, {controllerAvailable: false}]) {
    assert.throws(() => savedRouteExecutionSettings({...args, live: {...live, ...change}}), /其他指令/);
  }
  assert.throws(() => savedRouteExecutionSettings({...args, now: live.timestamp + 10000}), /真实相机/);
});

test('longer execution budget preserves the selected purple route and original prediction budget', () => {
  const live = makeLive(), result = savedPreview(), before = JSON.stringify(result);
  const payload = savedRouteExecutionSettings({id: result.id, result, layerIndex: 1, scene: 'Scene1', live,
    now: live.timestamp + 1000, settings: {budget: 1500, speed: 3}});
  assert.equal(payload.budget, 1500);
  assert.equal(payload.id, 'visible-preview');
  assert.equal(payload.layer, 1);
  assert.equal(result.options.budget, 300);
  assert.equal(JSON.stringify(result), before);
});
