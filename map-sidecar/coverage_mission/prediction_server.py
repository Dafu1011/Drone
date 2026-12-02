"""Local preassessment console with an explicitly started AirSim exploration loop."""
import argparse
from collections import OrderedDict
from datetime import datetime
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
import socket
import threading
import time
import traceback
from urllib.parse import parse_qs, urlparse
from urllib.request import build_opener, ProxyHandler
import uuid
import webbrowser

import numpy as np
from PIL import Image

from .district import DistrictAtlas
from .search_targets import scene_world
from .world import demo_world

ROOT = Path(__file__).resolve().parents[1]
WEB = Path(__file__).parent / 'web'
SCENES = tuple('Scene' + str(i) for i in range(1, 7))


def atomic_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    temp.replace(path)


def geometry_fingerprint(world):
    digest = hashlib.sha256()
    digest.update(json.dumps(dict(bounds=world.bounds, resolution=world.resolution, shape=world.surface.shape,
                                  metadata=world.metadata), sort_keys=True).encode('utf-8'))
    for array in (world.surface, world.ground, world.target, world.known):
        digest.update(np.ascontiguousarray(array).tobytes())
    labels = getattr(world, 'calibration_labels', None)
    if labels is not None:
        digest.update(np.ascontiguousarray(labels).tobytes())
    target_area = getattr(world, 'target_area', None)
    if target_area is not None:
        digest.update(np.ascontiguousarray(target_area).tobytes())
    return digest.hexdigest()


def engine_fingerprint():
    digest = hashlib.sha256()
    folder = Path(__file__).parent
    for name in ('prediction.py', 'scene_ground_review.py', 'world.py',
                 'm1/camera_fov.py', 'm1/visibility_engine.py'):
        digest.update(name.encode('utf-8'))
        digest.update((folder/name).read_bytes())
    return digest.hexdigest()


def optical_fingerprint(world):
    upper = getattr(world, 'reviewed_optical_upper', None)
    if upper is None:
        return None
    return hashlib.sha256(np.ascontiguousarray(upper, dtype='<f8').tobytes()).hexdigest()


def _current_preview(world, preview):
    return (preview.get('geometryFingerprint') == geometry_fingerprint(world) and
            preview.get('engineFingerprint') == engine_fingerprint() and
            preview.get('opticalFingerprint') == optical_fingerprint(world))


class PredictionFlightBusy(ValueError):
    """An active flight prevents an offline preview from starting."""


class PredictionManager:
    def __init__(self, root=ROOT):
        self.root = Path(root)
        self.lock = threading.RLock()
        self.world_lock = threading.RLock()
        self.atlas = None
        self.worlds = {}
        self.backgrounds = {}
        self.imagery_metadata = {}
        self.jobs = OrderedDict()
        self.worker = None
        self.folder = self.root / 'coverage_runs' / 'prediction'
        self.live_lock = threading.RLock()
        self.live_session = None
        self.live_defaults = {}

    def live_state(self, clearance=None):
        with self.live_lock:
            if self.live_session is None:
                return dict(status='disconnected', connected=False, flightActive=False,
                            commandPending=None, sessionId=None, scene=None, timestamp=None)
            return self.live_session.state() if clearance is None else self.live_session.state(clearance)

    def _live_busy(self, *, prediction=False):
        state = self.live_state()
        command = state.get('commandPending')
        if prediction:
            command = command in ('start', 'execute')  # Read-only camera operations can overlap a preview.
        return bool(state.get('flightActive') or state.get('controlAcquisitionPending') or command or
                    state.get('status') in ('preflight', 'starting', 'planning', 'running', 'paused',
                                            'returning', 'landing', 'landing_failed', 'ownership_unconfirmed'))

    def live_connect(self, data):
        from .exploration_live import ExplorationSession
        from .exploration_planner import LiveRouteBuilder
        with self.live_lock:
            if self.live_session is not None:
                state = self.live_session.state()
                if state.get('workerActive') or self._live_busy():
                    raise ValueError('请先断开当前实时会话；飞行中须先完成返航降落。')
            job = self.job(data.get('id', ''))
            if job['status'] != 'complete' or job['scene'] not in SCENES:
                raise ValueError('请先完成真实 Scene 的预评估；合成场景不能控制 AirSim。')
            preview = job['result']
            world = self.world(job['scene'])
            if not _current_preview(world, preview):
                raise ValueError('地图或算法已经变化，请重新生成预评估。')
            layer = data.get('layer', 0)
            if isinstance(layer, bool) or not isinstance(layer, int) or not 0 <= layer < len(preview['layers']):
                raise ValueError('高度层编号无效。')
            self.live_defaults = dict(height=preview['layers'][layer]['height'])
            session = ExplorationSession(world, preview=preview, scene=job['scene'],
                                         route_builder=LiveRouteBuilder(preview),
                                         output_root=self.root/'coverage_runs'/'exploration')
            from .exploration_feed import ExplorationPublisher
            session.console_publisher = ExplorationPublisher(self.root, world)
            self.live_session = session
            return session.connect({k: data[k] for k in ('port', 'vehicle', 'camera') if k in data})

    def live_action(self, name, data):
        if name == 'connect':
            return self.live_connect(data)
        if name not in ('start', 'execute', 'pause', 'resume', 'stop', 'disconnect'):
            raise ValueError('不支持的实时探索命令。')
        with self.live_lock:
            if self.live_session is None:
                raise ValueError('请先只读连接 AirSim。')
            if name in ('start', 'execute') and self.worker and self.worker.is_alive():
                raise ValueError('请等待预评估完成再开始飞行。')
            if name == 'execute':
                from .saved_route import SavedRouteBuilder
                session = self.live_session
                state = session.state()
                if data.get('sessionId') != state.get('sessionId'):
                    raise ValueError('实时会话已变化，请刷新后执行。')
                if self._live_busy() or state.get('externalControllerActive'):
                    raise ValueError('已有任务控制或准备控制无人机，不能重复执行紫线。')
                job = self.job(data.get('id', ''))
                if job['status'] != 'complete' or job['scene'] != session.scene:
                    raise ValueError('所选紫线必须是当前实时连接 Scene 的已完成预评估。')
                preview = job['result']
                if not _current_preview(session.world, preview):
                    raise ValueError('紫线对应的地图或算法已经变化，请重新预评估。')
                layer = data.get('layer', 0)
                if isinstance(layer, bool) or not isinstance(layer, int) or not 0 <= layer < len(preview['layers']):
                    raise ValueError('紫线高度层编号无效。')
                session.route_builder = SavedRouteBuilder(preview, layer)
                settings = {k:v for k,v in data.items() if k not in ('id','layer','sessionId')}
                settings.update(executionMode='saved-route', height=preview['layers'][layer]['height'])
                return session.start(settings)
            if name == 'disconnect' and data.get('observationOnly'):
                current = self.live_session.state()
                if data.get('sessionId') != current.get('sessionId'):
                    raise ValueError('实时会话已变化，请刷新状态后重试连接。')
                if self._live_busy() or current.get('status') in ('planning', 'running', 'paused', 'returning', 'landing'):
                    raise ValueError('会话正在控制或准备飞行，不能通过重新观测中断它。')
            if name == 'start':
                from .exploration_planner import LiveRouteBuilder
                if self._live_busy():
                    raise ValueError('已有任务正在准备或执行飞行。')
                if data.get('prepareSceneStart') is True:
                    state = self.live_session.state()
                    if (not data.get('sessionId') or data['sessionId'] != state.get('sessionId') or
                            data.get('scene') != self.live_session.scene):
                        raise ValueError('实时会话或场景已变化，请刷新后重试起点校准。')
                self.live_session.route_builder = LiveRouteBuilder(self.live_session.preview)
                settings = dict(self.live_defaults, **data)
                settings.pop('executionMode', None)
                settings.pop('sessionId', None)
                settings.pop('scene', None)
                if settings.get('prepareSceneStart') is not True:
                    settings.pop('prepareSceneStart', None)
                return self.live_session.start(settings)
            return getattr(self.live_session, name)()

    def live_camera(self):
        with self.live_lock:
            if self.live_session is None:
                return b'', {}
            body, metadata = self.live_session.camera()
            metadata['sessionId'] = self.live_session.session_id
            return body, metadata

    def close_live(self):
        """Keep the process alive until its controller has completed cleanup."""
        session = self.live_session
        if session is None or not session.state().get('workerActive'):
            return
        session.disconnect()
        while session.state().get('workerActive'):
            state = session.state()
            if state.get('status') in ('landing_failed', 'ownership_unconfirmed'):
                print('Aircraft cleanup is pending. The existing session remains available for recovery.', flush=True)
                return False
            time.sleep(.2)
        return True

    def world(self, scene):
        if scene not in SCENES + ('block', 'single'):
            raise ValueError('请选择 Scene1～Scene6 或合成场景。')
        with self.world_lock:
            if scene not in self.worlds:
                if scene in ('block', 'single'):
                    world = demo_world(scene)
                else:
                    if self.atlas is None:
                        self.atlas = DistrictAtlas(self.root)
                    world = scene_world(self.atlas, scene)
                    world.name = scene + ' · 多高度探索预评估'
                self.worlds[scene] = world
            return self.worlds[scene]

    def scenes(self):
        manifest = self.root / 'data' / 'atlas-current.json'
        regions = json.loads(manifest.read_text(encoding='utf-8-sig'))['regions'] if manifest.exists() else []
        result = []
        for scene in SCENES:
            item = next((r for r in regions if r['id'] == scene), None)
            if item:
                result.append(dict(id=scene, name=scene, bounds=item['bounds']))
        result += [dict(id='block', name='合成街区'), dict(id='single', name='合成单楼')]
        return dict(scenes=result, predictionOnly=True, flightControl=False, supportsLiveExploration=True)

    def build(self, data):
        with self.live_lock:
            return self._start_prediction(data)

    def _start_prediction(self, data):
        if not isinstance(data, dict):
            raise ValueError('请求必须是参数对象。')
        if self._live_busy(prediction=True):
            raise PredictionFlightBusy('当前飞行会话正在执行指令，待任务结束并释放控制权后可重新计算预测。')
        scene = data.get('scene', 'Scene1')
        if scene not in SCENES + ('block', 'single'):
            raise ValueError('不支持该区域；首版提供 Scene1～Scene6。')
        options = {k: v for k, v in data.items() if k != 'scene'}
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise ValueError('已有预评估正在计算，请等待完成。')
            job_id = datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:8]
            job = dict(id=job_id, status='running', scene=scene, options=options,
                       progress=dict(message='读取区域几何与地面掩膜', fraction=0.),
                       createdAt=time.time(), predictionOnly=True)
            self.jobs[job_id] = job
            while len(self.jobs) > 8:
                self.jobs.popitem(last=False)

            def progress(*args, **kwargs):
                if args and isinstance(args[0], dict):
                    value = dict(args[0])
                elif len(args) >= 2 and isinstance(args[0], (int, float)):
                    value = dict(fraction=float(args[0]), message=str(args[1]))
                else:
                    value = dict(message=str(args[0]) if args else kwargs.get('message', '计算中'))
                    if len(args) > 1:
                        value['fraction'] = float(args[1])
                value.update(kwargs)
                if 'stage' in value and 'message' not in value:
                    heights = options.get('heights', [20, 30, 50])
                    height = value.get('height')
                    index = heights.index(height) if height in heights else 0
                    done, total = value.get('completed', 0), max(1, value.get('total', 1))
                    stage = value['stage']
                    if stage == 'complete':
                        value.update(message='预评估完成', fraction=1.)
                    elif stage == 'route':
                        value.update(message=f'{height:g} 米：连接安全航段并优化累计覆盖',
                                     fraction=(index+.85)/len(heights))
                    elif stage == 'candidates':
                        value.update(message=f'{height:g} 米：计算候选视点 {done}/{total}',
                                     fraction=(index+.8*done/total)/len(heights))
                    else:
                        value.update(message=f'{height:g} 米：构建可飞空域与候选视点',
                                     fraction=index/len(heights))
                with self.lock:
                    job['progress'] = value

            def work():
                started = time.perf_counter()
                try:
                    from .prediction import build_prediction
                    world = self.world(scene)
                    result = build_prediction(world, options, progress)
                    result.update(id=job_id, scene=scene, predictionOnly=True, actualObservedArea=0.,
                                  elapsedComputation=round(time.perf_counter()-started, 3))
                    result['sourceMetadata'] = dict(world.metadata)
                    # Fingerprint actual geometry, not just an atlas name; exported
                    # predictions can be audited after a later calibration change.
                    result['geometryFingerprint'] = geometry_fingerprint(world)
                    result['engineFingerprint'] = engine_fingerprint()
                    result['opticalFingerprint'] = optical_fingerprint(world)
                    json.dumps(result, allow_nan=False)
                    with self.lock:
                        job.update(status='complete', result=result, completedAt=time.time(),
                                   progress=dict(message='预评估完成，可切换高度与观察点', fraction=1.))
                    atomic_json(self.folder / (job_id + '.json'), job)
                    atomic_json(self.folder / (scene + '-latest.json'), job)
                except Exception as error:
                    traceback.print_exc()
                    with self.lock:
                        job.update(status='error', error=str(error), completedAt=time.time())
                    try:
                        atomic_json(self.folder / (job_id + '.json'), job)
                    except OSError:
                        pass

            self.worker = threading.Thread(target=work, name='visibility-preassessment', daemon=True)
            self.worker.start()
            return dict(id=job_id, status='running', scene=scene)

    def job(self, job_id):
        with self.lock:
            if job_id not in self.jobs:
                raise ValueError('预评估记录不存在，请重新生成。')
            return dict(self.jobs[job_id])

    def latest(self, scene):
        if scene not in SCENES + ('block', 'single'):
            raise ValueError('区域不存在。')
        with self.lock:
            for job in reversed(list(self.jobs.values())):
                if job['scene'] == scene and job['status'] in ('running', 'complete'):
                    if job['status'] == 'running' or _current_preview(self.world(scene), job['result']):
                        return dict(job)
                    break
        # Persisted results are available as historical previews, never silently
        # merged with a changed map or with an actual mission's observation state.
        path = self.folder / (scene + '-latest.json')
        if path.exists():
            job = json.loads(path.read_text(encoding='utf-8'))
            result = job.get('result', {})
            if job.get('status') != 'complete' or not _current_preview(self.world(scene), result):
                return dict(status='stale', scene=scene,
                            message='保存的预评估对应旧地图或算法，需重新生成。')
            job['historicalPreview'] = True
            with self.lock:
                self.jobs[job['id']] = job
            return job
        return dict(status='empty', scene=scene)

    def view(self, data):
        from .prediction import evaluate_view
        job = self.job(data.get('id', ''))
        if job['status'] != 'complete':
            raise ValueError('请先完成全局预评估。')
        if not _current_preview(self.world(job['scene']), job['result']):
            raise ValueError('几何、光学证据或预测算法版本已变化，请重新生成预测。')
        layer_index = data.get('layer', 0)
        if isinstance(layer_index, bool) or not isinstance(layer_index, int):
            raise ValueError('高度层编号无效。')
        options = {k: data[k] for k in ('x', 'y', 'yaw', 'pitch', 'candidate') if k in data}
        return evaluate_view(self.world(job['scene']), job['result'], layer_index, options)

    def background(self, scene):
        with self.world_lock:
            if scene in self.backgrounds:
                return self.backgrounds[scene]
            world = self.world(scene)
            if scene in SCENES:
                from .prediction_imagery import export_scene_imagery
                path, metadata = export_scene_imagery(self.root, self.atlas.atlas, scene, world.bounds)
                if world.metadata.get('groundReview'):
                    path=self.root/'data'/'scene-ground-review'/world.metadata['groundMaskRevision']/(scene+'-preview.png')
                    metadata=dict(metadata,overviewSources='Registered UHD survey with legacy overview behind transparent samples',
                                  sha256=hashlib.sha256(path.read_bytes()).hexdigest(),pngBytes=path.stat().st_size)
                self.imagery_metadata[scene] = metadata
                self.backgrounds[scene] = path.read_bytes()
                return self.backgrounds[scene]
            x, y, X, Y = world.bounds
            scale = min(3072/(X-x), 3072/(Y-y))
            output = Image.new('RGB', (round((X-x)*scale), round((Y-y)*scale)), (230, 236, 234))
            buffer = io.BytesIO()
            output.save(buffer, format='PNG')
            self.backgrounds[scene] = buffer.getvalue()
            self.imagery_metadata[scene] = dict(scene=scene, synthetic=True, width=output.width,
                                                height=output.height, bounds=list(world.bounds))
            return self.backgrounds[scene]

    def background_metadata(self, scene):
        self.background(scene)
        info=dict(self.imagery_metadata[scene])
        world=self.world(scene)
        review=world.metadata.get('groundReview')
        if review:
            from .scene_detail_survey import detail_index
            _,index=detail_index(self.root,self.atlas.atlas)
            tiles=review['imagery']['tiles']
            info['detail']=dict(**review['imagery'],revision=world.metadata['groundMaskRevision'],
                sources=[dict(id=t['id'],bounds=t['bounds']) for t in index['tiles'] if t['id'] in tiles])
            info['groundReview']=dict(checked=review['testedArea'],confirmed=review['newlyVerifiedGroundArea'],
                                      pending=review['remainingPendingArea'])
        return info

    def detail_image(self,scene,tile):
        world=self.world(scene)
        review=world.metadata.get('groundReview')
        if not review or scene not in SCENES:raise ValueError('Scene UHD survey is unavailable')
        if tile is None:
            path=self.root/'data'/'scene-ground-review'/world.metadata['groundMaskRevision']/(scene+'-2.5cm.png')
        else:
            if tile not in review['imagery']['tiles']:raise ValueError('Tile is outside the selected Scene')
            from .scene_detail_survey import detail_index,detail_tile_path
            folder,index=detail_index(self.root,self.atlas.atlas)
            path=detail_tile_path(folder,index,tile)
        return path

    def native_maps(self, scene):
        if scene not in SCENES:
            raise ValueError('原生三类地图仅提供 Scene1～Scene6。')
        path = self.root/'coverage_runs'/'scene-maps'/scene/'manifest.json'
        if not path.is_file():
            raise ValueError('该场景尚未导出原生 G/H/F 地图。')
        metadata = json.loads(path.read_text(encoding='utf-8'))
        if metadata.get('geometryFingerprint') != geometry_fingerprint(self.world(scene)):
            raise ValueError('原生三类地图对应旧几何，请重新导出。')
        return metadata

    def native_map_asset(self, scene, layer=None):
        self.native_maps(scene)
        if layer is not None and layer not in ('G', 'G-domain', 'G-review', 'H', 'H-relative', 'F-20m', 'F-30m', 'F-50m'):
            raise ValueError('地图图层编号无效。')
        filename = 'maps.npz' if layer is None else layer+'.png'
        return (self.root/'coverage_runs'/'scene-maps'/scene/filename).read_bytes()


def create_server(port=8771, manager=None):
    manager = manager or PredictionManager()

    class Handler(BaseHTTPRequestHandler):
        def send(self, value, status=200, mime='application/json; charset=utf-8', headers=None):
            body = value if isinstance(value, bytes) else json.dumps(value, ensure_ascii=False, allow_nan=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            for name, value in (headers or {}).items():
                self.send_header(name, str(value))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def allowed(self):
            origins = (f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}')
            origin = self.headers.get('Origin')
            return self.headers.get('Host') in origins and (origin is None or origin in tuple('http://' + h for h in origins))

        def do_GET(self):
            try:
                if not self.allowed():
                    self.send(dict(error='Invalid local origin'), 403)
                    return
                uri = urlparse(self.path)
                query = parse_qs(uri.query)
                path = uri.path
                if path == '/api/prediction/scenes':
                    self.send(manager.scenes())
                elif path == '/api/prediction/latest':
                    self.send(manager.latest(query.get('scene', ['Scene1'])[0]))
                elif path.startswith('/api/prediction/jobs/'):
                    self.send(manager.job(path.rsplit('/', 1)[-1]))
                elif path == '/api/prediction/background':
                    self.send(manager.background(query.get('scene', ['Scene1'])[0]), mime='image/png')
                elif path == '/api/prediction/background-info':
                    self.send(manager.background_metadata(query.get('scene', ['Scene1'])[0]))
                elif path == '/api/prediction/detail-image':
                    import shutil
                    name=query.get('scene',['Scene1'])[0]
                    tile=query.get('tile',[None])[0]
                    file=manager.detail_image(name,tile)
                    with file.open('rb') as stream:
                        self.send_response(200)
                        self.send_header('Content-Type','image/png')
                        self.send_header('Content-Length',str(file.stat().st_size))
                        if tile is None:self.send_header('Content-Disposition','attachment; filename="'+name+'-2.5cm.png"')
                        self.end_headers()
                        try:shutil.copyfileobj(stream,self.wfile,length=256*1024)
                        except (BrokenPipeError,ConnectionResetError):pass
                elif path == '/api/prediction/maps':
                    self.send(manager.native_maps(query.get('scene', ['Scene1'])[0]))
                elif path == '/api/prediction/map-layer':
                    self.send(manager.native_map_asset(query.get('scene', ['Scene1'])[0],
                              query.get('layer', ['G'])[0]), mime='image/png')
                elif path == '/api/prediction/map-data':
                    scene = query.get('scene', ['Scene1'])[0]
                    body = manager.native_map_asset(scene)
                    self.send(body, mime='application/octet-stream',
                              headers={'Content-Disposition': 'attachment; filename="'+scene+'-GHF.npz"'})
                elif path == '/api/prediction/health':
                    self.send(dict(service='exploration-preassessment', schema=1,
                                   flightControl=bool(manager.live_state().get('flightActive')),
                                   supportsLiveExploration=True))
                elif path == '/api/prediction/live/state':
                    radius = query.get('clearance', [None])[0]
                    self.send(manager.live_state(float(radius) if radius is not None else None))
                elif path == '/api/prediction/live/camera':
                    body, metadata = manager.live_camera()
                    requested = query.get('sessionId', [None])[0]
                    if requested and requested != metadata.get('sessionId'):
                        self.send(dict(error='实时会话已变化'), 409)
                    elif body and metadata.get('fresh'):
                        self.send(body, mime='image/png', headers={
                            'X-Session-Id': metadata['sessionId'],
                            'X-Observation-Timestamp': metadata['timestamp']})
                    else:
                        self.send(dict(error='尚未收到真实相机图像', metadata=metadata), 404)
                else:
                    files = {'/': ('prediction.html', 'text/html; charset=utf-8'),
                             '/prediction': ('prediction.html', 'text/html; charset=utf-8'),
                             '/prediction.mjs': ('prediction.mjs', 'text/javascript; charset=utf-8'),
                             '/prediction.css': ('prediction.css', 'text/css; charset=utf-8')}
                    if path not in files:
                        self.send(dict(error='Not found'), 404)
                        return
                    name, mime = files[path]
                    self.send((WEB/name).read_bytes(), mime=mime)
            except (ValueError, KeyError, IndexError, TypeError) as error:
                self.send(dict(error=str(error)), 400)
            except Exception as error:
                traceback.print_exc()
                self.send(dict(error=str(error)), 500)

        def do_POST(self):
            try:
                if not self.allowed():
                    self.send(dict(error='Invalid local origin'), 403)
                    return
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 65536:
                    raise ValueError('Invalid request size')
                data = json.loads(self.rfile.read(length).decode('utf-8'))
                if not isinstance(data, dict):
                    raise ValueError('Expected parameter object')
                path = urlparse(self.path).path
                if path == '/api/prediction/build':
                    self.send(manager.build(data), 202)
                elif path == '/api/prediction/view':
                    self.send(manager.view(data))
                elif path.startswith('/api/prediction/live/'):
                    self.send(manager.live_action(path.rsplit('/', 1)[-1], data), 202)
                else:
                    self.send(dict(error='Not found'), 404)
            except PredictionFlightBusy as error:
                self.send(dict(error=str(error), code='flight_busy'), 409)
            except (ValueError, KeyError, IndexError, TypeError) as error:
                self.send(dict(error=str(error)), 400)
            except Exception as error:
                traceback.print_exc()
                self.send(dict(error=str(error)), 500)

    class PreviewHTTPServer(ThreadingHTTPServer):
        # On Windows SO_REUSEADDR can bind two live HTTP listeners to one port.
        # Exclusive ownership avoids a later launcher stealing preview requests.
        allow_reuse_address = not hasattr(socket, 'SO_EXCLUSIVEADDRUSE')

        def server_bind(self):
            if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
                self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            super().server_bind()

    server = PreviewHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    server.prediction_manager = manager
    return server


def running_preview(port):
    try:
        url = 'http://127.0.0.1:%s/api/prediction/health' % port
        with build_opener(ProxyHandler({})).open(url, timeout=2) as response:
            health = json.load(response)
        return health.get('service') == 'exploration-preassessment' and health.get('schema') == 1
    except Exception:
        return False


def main():
    parser = argparse.ArgumentParser(description='多高度探索预评估；页面可显式连接 AirSim 并执行探索，不运行目标检测。')
    parser.add_argument('--port', type=int, default=8771)
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    url = 'http://127.0.0.1:%s/' % args.port
    if running_preview(args.port):
        print('Exploration preassessment is already running: ' + url, flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        return
    try:
        server = create_server(args.port)
    except OSError:
        if not running_preview(args.port):
            raise RuntimeError('端口 %s 已占用或无法绑定；请使用 --port 指定其他端口。' % args.port)
        print('Exploration preassessment is already running: ' + url, flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        return
    url = 'http://127.0.0.1:%s/' % server.server_port
    print('Exploration preassessment: ' + url, flush=True)
    print('Preview starts without AirSim control. Use the live panel to connect, then explicitly start exploration.', flush=True)
    if not args.no_browser:
        threading.Timer(.5, lambda: webbrowser.open(url)).start()
    while True:
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print('Stopping live exploration and completing aircraft cleanup...', flush=True)
        if server.prediction_manager.close_live() is False:
            # A failed landing must not terminate the hover worker or take away
            # the page's stop/retry control. The listener remains available.
            continue
        server.server_close()
        break


if __name__ == '__main__':
    main()
