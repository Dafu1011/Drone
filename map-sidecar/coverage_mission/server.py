"""Local mission API and five-layer coverage console. python -m coverage_mission.server"""
import argparse
import io
import json
import mimetypes
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import threading
import time
from urllib.parse import urlparse,parse_qs
import numpy as np
from PIL import Image
from .world import demo_world,atlas_world
from .mission import Mission
from .planner import Config
from .benchmark import run_benchmarks
from .district import DistrictAtlas
from .district_mission import DistrictMission
from .search import SearchMission,SearchPolicy
from .search_targets import load_task,scene_world,configure_navigation,LocalVisualDetector,IdealSyntheticDetector
from .search_benchmark import run_search_benchmarks
from .live_feed import LiveReader
from .target_annotation import annotation,reference_path

ROOT=Path(__file__).resolve().parents[1]
WEB=Path(__file__).parent/'web'

class Manager:
    def __init__(self,root=ROOT):
        self.root=Path(root); self.lock=threading.RLock(); self.worker=None; self.pause=False; self.stop=False
        self.district=None
        if (self.root/'data/coverage-district01/manifest.json').exists():self.district=DistrictAtlas(self.root)
        self.mission=DistrictMission(self.district,Config(budget=300,max_altitude=80)) if self.district else Mission(demo_world())
        self.cached=self.mission.public(); self.benchmark=None; self.bench_worker=None
        self.background=None
        self.cli=LiveReader(self.root);self.follow_cli=True;self.dismissed_cli_id=None

    def active(self): return self.worker is not None and self.worker.is_alive()

    def configure(self,data):
        with self.lock:
            external=self.cli.state()
            if external and external['workerActive']:raise ValueError('A CLI flight is active; map view changes do not require reconfiguring the mission')
            if self.active(): raise ValueError('Pause or stop the current mission before configuring')
            source=data.get('source','block'); r=float(data.get('resolution',1 if source in ('single','block') else 2))
            if r not in (.5,1,2,4): raise ValueError('Resolution must be 0.5, 1, 2 or 4 metres')
            cfg=Config(budget=float(data.get('budget',120)),max_altitude=float(data.get('maxAltitude',60)))
            if data.get('objective')=='target_search':
                if source=='District01':raise ValueError('目标搜索请先选择 Scene1 等任务区域；全南区仍可用于覆盖任务。')
                if source in ('single','block'):
                    world=demo_world(source,r)
                    ids=np.flatnonzero(world.target.ravel());cell=int(ids[len(ids)*3//4])
                    detector=IdealSyntheticDetector(world,None if data.get('syntheticAbsent',False) else cell)
                    task=dict(id='synthetic',description='合成地面目标 · 仅回归验证',scope='ground')
                    policy=SearchPolicy(scope='ground')
                else:
                    if self.district is None:self.district=DistrictAtlas(self.root)
                    world=scene_world(self.district,source);task=load_task(self.root,str(data.get('taskId','1')),source)
                    detector=LocalVisualDetector(task);policy=SearchPolicy()
                m=SearchMission(world,cfg,data.get('strategy','dynamic'),detector=detector,task=task,policy=policy)
                configure_navigation(m)
            elif source=='District01':
                if self.district is None:self.district=DistrictAtlas(self.root)
                m=DistrictMission(self.district,cfg,data.get('strategy','dynamic'))
            else:
                world=demo_world(source,r) if source in ('single','block') else scene_world(self.district,source) if self.district else atlas_world(self.root,source,r,float(data.get('ground',0)))
                m=Mission(world,cfg,data.get('strategy','dynamic'))
            if self.mission.adapter: self.mission.adapter.close()
            self.mission=m; self.cached=m.public(); self.background=None;self.follow_cli=False
            self.dismissed_cli_id=external['id'] if external else None
            return self.state(True)

    def state(self,world=False):
        with self.lock:
            if not self.active():
                external=self.cli.state(world)
                if external is not None and (self.follow_cli or external['id']!=self.dismissed_cli_id):
                    self.follow_cli=True;return {**external,'benchmark':self.benchmark}
            data=dict(self.cached)
            if self.active() and self.stop: data['status']='stopping'
            elif self.active() and self.pause: data['status']='pausing'
            data['workerActive']=self.active(); data['benchmark']=self.benchmark
            if self.mission.adapter and self.mission.adapter.control:
                a=self.mission.adapter
                data['controller']=dict(alive=bool(a.control_worker and a.control_worker.is_alive()),error=a.control_error,target=a.target.public())
            if world:
                surface=getattr(self.mission,'surface_coverage',None)
                data['world']=(surface.world if surface else self.mission.world).public()
            return data

    def start(self,single=False):
        with self.lock:
            if self.active(): raise ValueError('Mission is already running')
            if self.mission.status in ('preview','complete','stopped','error'):
                raise ValueError('Configure a new mission, or connect live depth for an atlas ROI')
            self.pause=False; self.stop=False
            self.cached={**self.cached,'status':'running'}
            def work():
                try:
                    if self.mission.status=='paused': self.mission.status='running'
                    checkpoint=len(self.mission.coverage.events)
                    while not self.pause and not self.stop:
                        self.mission.tick()
                        if len(self.mission.coverage.events)-checkpoint>=20:
                            self.mission.save(self.root/'coverage_runs');checkpoint=len(self.mission.coverage.events)
                        with self.lock: self.cached=self.mission.public()
                        if self.mission.status in ('complete','error','stopped'): break
                        if single: self.pause=True; break
                        time.sleep(.06 if not self.mission.adapter else .2)
                    if self.stop: self.mission.finish('stopped','user_stop')
                    elif self.pause and self.mission.status=='running': self.mission.status='paused'
                    if self.mission.adapter:
                        if self.mission.status=='paused': self.mission.adapter.hold()
                        else: self.mission.adapter.close()
                except Exception as exc:
                    if self.mission.adapter:
                        try:
                            actual=self.mission.adapter.vehicle_pose();self.mission._clock()
                            self.mission.trail.append([actual.x,actual.y,actual.z,self.mission.elapsed,actual.yaw,actual.pitch]);self.mission.pose=actual
                        except Exception:pass
                    self.mission.finish('error',str(exc))
                    if self.mission.adapter:
                        try: self.mission.adapter.close()
                        except Exception: pass
                finally:
                    try: self.mission.save(self.root/'coverage_runs')
                    except Exception as exc: self.mission.reason+='; recording failed: '+str(exc)
                    with self.lock: self.cached=self.mission.public()
            self.worker=threading.Thread(target=work,daemon=True); self.worker.start()
            return {'ok':True}

    def halt(self):
        with self.lock:
            self.stop=True
            if not self.active():
                if self.mission.adapter: self.mission.adapter.close()
                self.mission.finish('stopped','user_stop');self.mission.save(self.root/'coverage_runs')
                self.cached=self.mission.public()
        return {'ok':True}

    def live(self,data):
        from .airsim_adapter import AirSimAdapter
        with self.lock:
            if self.active(): raise ValueError('Stop the current mission first')
            old=self.mission
            if old.adapter: old.adapter.close()
            adapter=AirSimAdapter(old.world,port=int(data.get('port',41451)),vehicle=data.get('vehicle',''),
                                  camera=data.get('camera','0'),control=data.get('control',False) is True)
            try:
                home=adapter.vehicle_pose()
                if adapter.control:
                    old.config.speed=2.;old.config.sample_seconds=2.;old.config.reserve=20.
                if isinstance(old,SearchMission):
                    mission=SearchMission(old.world,old.config,old.strategy,home,adapter,detector=old.detector,task=old.search.task,policy=old.search.policy)
                    configure_navigation(mission)
                else:
                    mission=DistrictMission(self.district,old.config,old.strategy,home,adapter) if old.world.metadata.get('region')=='District01' else Mission(old.world,old.config,old.strategy,home,adapter)
                if not mission.planner.safe_segment(home.position,home.position):
                    raise ValueError('Vehicle must be inside known ROI geometry at a permitted safe height')
                self.mission=mission; self.cached=mission.public()
            except Exception:
                adapter.close(); raise
        return self.start()

    def compare(self,search=False):
        with self.lock:
            if self.active(): raise ValueError('Pause the mission before running comparison')
            if self.bench_worker and self.bench_worker.is_alive(): raise ValueError('Comparison already running')
            self.benchmark={'status':'running','rows':[],'objective':'target_search' if search else 'coverage'}
            def progress(row):
                with self.lock: self.benchmark['rows'].append(row)
            def work():
                try:
                    report=run_search_benchmarks(self.root/'coverage_runs/search-benchmark',progress=progress) if search else run_benchmarks(self.root/'coverage_runs/benchmark',budget=self.mission.config.budget,progress=progress)
                    with self.lock: self.benchmark={**report,'status':'complete'}
                except Exception as exc:
                    with self.lock: self.benchmark={'status':'error','error':str(exc)}
            self.bench_worker=threading.Thread(target=work,daemon=True); self.bench_worker.start()
            return {'ok':True}

    def atlas_image(self):
        if self.background: return self.background
        world=self.mission.world
        if world.metadata.get('source')!='atlas': raise ValueError('Not an atlas ROI')
        manifest=json.loads((self.root/'data/atlas-current.json').read_text(encoding='utf-8-sig'))
        if manifest['version']!=world.metadata['atlasVersion']: raise ValueError('Atlas version changed')
        x,y,X,Y=world.bounds; scale=min(2048/(X-x),2048/(Y-y)); w,h=round((X-x)*scale),round((Y-y)*scale)
        output=Image.new('RGB',(w,h),(228,233,234))
        for t in sorted(manifest['tiles'],key=lambda t:-t['resolution']):
            a,b,A,B=t['bounds']
            if A<=x or a>=X or B<=y or b>=Y or t.get('status')!='captured': continue
            if t['resolution']<.2: continue  # 0.25m display tiles avoid decoding giant 0.1m frames
            path=self.root/'data/atlases'/manifest['version']/(t['id']+'-rgb.png')
            if not path.exists(): continue
            with Image.open(path) as im:
                cx,cy,cX,cY=max(x,a),max(y,b),min(X,A),min(Y,B)
                crop=im.crop(((cx-a)/(A-a)*im.width,(B-cY)/(B-b)*im.height,(cX-a)/(A-a)*im.width,(B-cy)/(B-b)*im.height))
                left,top=round((cx-x)*scale),round((Y-cY)*scale)
                right,bottom=round((cX-x)*scale),round((Y-cy)*scale)
                if right>left and bottom>top: output.paste(crop.resize((right-left,bottom-top),Image.Resampling.LANCZOS),(left,top))
        buf=io.BytesIO();output.save(buf,format='PNG'); self.background=buf.getvalue();return self.background


def create_server(port=8770,manager=None):
    manager=manager or Manager()
    class Handler(BaseHTTPRequestHandler):
        def send(self,value,status=200,mime='application/json; charset=utf-8'):
            body=value if isinstance(value,bytes) else json.dumps(value,ensure_ascii=False,allow_nan=False).encode('utf-8')
            self.send_response(status);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(body)

        def allowed(self):
            host=self.headers.get('Host','')
            return host in (f'127.0.0.1:{self.server.server_port}',f'localhost:{self.server.server_port}')

        def do_GET(self):
            try:
                if not self.allowed(): self.send({'error':'Invalid host'},403);return
                path=urlparse(self.path).path
                if path=='/api/coverage/state': self.send(manager.state());return
                if path=='/api/coverage/world': self.send(manager.state(True));return
                if path in ('/api/coverage/target-annotation','/api/coverage/target-reference'):
                    q=parse_qs(urlparse(self.path).query);task=q.get('task',[''])[0];region=q.get('region',[None])[0]
                    if path.endswith('target-annotation'):self.send(annotation(manager.root,task,region))
                    else:
                        image=reference_path(manager.root,task,region)
                        self.send(image.read_bytes(),mime=mimetypes.guess_type(str(image))[0] or 'image/png')
                    return
                if path=='/api/coverage/district-map':
                    if manager.district is None:manager.district=DistrictAtlas(manager.root)
                    self.send(manager.district.imagery());return
                if path=='/api/coverage/district-point':
                    if manager.district is None:manager.district=DistrictAtlas(manager.root)
                    q=parse_qs(urlparse(self.path).query);xy=[float(q['x'][0]),float(q['y'][0])]
                    if not np.isfinite(xy).all():raise ValueError('Invalid map point')
                    z,g,l=manager.district.query([xy])
                    self.send(dict(surface=float(z[0]) if np.isfinite(z[0]) else None,
                        ground=float(g[0]) if np.isfinite(g[0]) else None,label=int(l[0]),resolution=.5));return
                if path=='/api/coverage/district-tile':
                    if manager.district is None:manager.district=DistrictAtlas(manager.root)
                    query=parse_qs(urlparse(self.path).query);tile_id=query.get('id',[''])[0];layer=query.get('layer',['rgb'])[0]
                    tile=next((t for t in manager.district.imagery()['tiles'] if t['id']==tile_id),None)
                    if tile is None or layer not in ('rgb','height','difficulty','mask','unknown'):raise ValueError('Unknown district tile')
                    if tile.get('kind')=='scene-detail-rgb':
                        if layer!='rgb':raise ValueError('Scene detail tile contains measured RGB')
                        from .scene_detail_survey import detail_index,detail_tile_path
                        folder,index=detail_index(manager.root,manager.district.atlas)
                        f=detail_tile_path(folder,index,tile['source'])
                        self.send(f.read_bytes(),mime='image/png');return
                    if layer in ('mask','unknown'):
                        native=next((t for t in manager.district.meta['tiles'] if t['coreBounds']==tile['coreBounds']),None)
                        if native is None:raise ValueError('No whole-district ground calibration for this tile; use Scene mask')
                        a=manager.district.tile(native)['labels'];rgba=np.zeros((*a.shape,4),np.uint8)
                        rgba[a==0]=[144,161,174,180]
                        if layer=='mask':rgba[a==1]=[62,177,136,145];rgba[a==2]=[71,88,104,190]
                        output=io.BytesIO();Image.fromarray(rgba).save(output,format='PNG');self.send(output.getvalue(),mime='image/png')
                    else:
                        f=manager.root/'data/atlases'/manager.district.atlas['version']/(tile_id+'-'+layer+'.png')
                        self.send(f.read_bytes(),mime='image/png')
                    return
                if path=='/api/coverage/live-evidence':
                    f=manager.root/'coverage_runs/district01-live/acceptance.json'
                    self.send(json.loads(f.read_text(encoding='utf-8')) if f.exists() else {'status':'pending'});return
                if path=='/api/coverage/live-replay':
                    self.send((manager.root/'coverage_runs/district01-live/mission.json').read_bytes());return
                if path=='/api/coverage/live-camera':
                    if manager.follow_cli:
                        image=manager.cli.camera()
                        if image:self.send(image,mime='image/png');return
                    adapter=manager.mission.adapter
                    image=adapter.latest_rgb if adapter and adapter.latest_rgb else None
                    if not image:
                        f=manager.root/'coverage_runs/district01-live/after-camera.png'
                        if not f.exists():f=manager.root/'coverage_runs/district01-live/airborne-camera.png'
                        image=f.read_bytes()
                    self.send(image,mime='image/png');return
                if path=='/api/coverage/export':
                    if manager.follow_cli and manager.cli.state():
                        if manager.cli.state()['workerActive']:raise ValueError('Wait for the CLI flight and landing to finish before exporting')
                        self.send(manager.cli.replay());return
                    if manager.active(): raise ValueError('Pause before exporting a consistent replay')
                    self.send(manager.mission.public(True));return
                if path=='/api/coverage/atlas-image':
                    with manager.lock: content=manager.atlas_image()
                    self.send(content,mime='image/png');return
                if path=='/api/coverage/benchmark':
                    p=manager.root/'coverage_runs/benchmark/benchmark.json'
                    active=manager.benchmark if manager.benchmark and manager.benchmark.get('objective')!='target_search' else None
                    self.send(active or (json.loads(p.read_text(encoding='utf-8')) if p.exists() else {'rows':[]}));return
                if path=='/api/coverage/benchmark-replay':
                    folder=manager.root/'coverage_runs/benchmark'
                    report=json.loads((folder/'benchmark.json').read_text(encoding='utf-8'))
                    index=int(parse_qs(urlparse(self.path).query).get('row',['-1'])[0])
                    if not 0<=index<len(report['rows']): raise ValueError('Invalid experiment row')
                    name=report['rows'][index]['replay']
                    if Path(name).name!=name or not name.endswith('.json'): raise ValueError('Invalid replay file')
                    self.send((folder/name).read_bytes());return
                if path=='/api/coverage/search-benchmark':
                    p=manager.root/'coverage_runs/search-benchmark/search-benchmark.json'
                    active=manager.benchmark if manager.benchmark and manager.benchmark.get('objective')=='target_search' else None
                    self.send(active or (json.loads(p.read_text(encoding='utf-8')) if p.exists() else {'rows':[]}));return
                if path=='/api/coverage/search-replay':
                    folder=manager.root/'coverage_runs/search-benchmark'
                    report=json.loads((folder/'search-benchmark.json').read_text(encoding='utf-8'))
                    index=int(parse_qs(urlparse(self.path).query).get('row',['-1'])[0])
                    if not 0<=index<len(report['rows']):raise ValueError('Invalid experiment row')
                    name=report['rows'][index]['replay']
                    if Path(name).name!=name or not name.endswith('.json'):raise ValueError('Invalid replay')
                    self.send((folder/name).read_bytes());return
                if path=='/api/coverage/cli-replay':self.send(manager.cli.replay());return
                if path=='/api/coverage/task-options':
                    region=parse_qs(urlparse(self.path).query).get('region',['Scene1'])[0]
                    rows=json.loads((manager.root.parent/'CityAVOS/data/target_information_605.json').read_text(encoding='utf-8-sig'))
                    self.send([dict(id=str(r['mission_id']),description=r['target_text']) for r in rows if 'Scene'+str(r['scene_id'])==region]);return
                files={'/':'index.html','/coverage':'index.html','/app.mjs':'app.mjs','/style.css':'style.css','/replay.mjs':'replay.mjs','/district-view.mjs':'district-view.mjs','/coverage-display.mjs':'coverage-display.mjs'}
                files['/surface-view.mjs']='surface-view.mjs'
                files['/target-overlay.mjs']='target-overlay.mjs'
                name=files.get(path)
                if not name: self.send({'error':'Not found'},404);return
                mime='text/javascript' if name.endswith('.mjs') else 'text/css' if name.endswith('.css') else 'text/html; charset=utf-8'
                self.send((WEB/name).read_bytes(),mime=mime)
            except Exception as exc: self.send({'error':str(exc)},400)

        def do_POST(self):
            try:
                origin=self.headers.get('Origin')
                if not self.allowed() or origin and origin not in (f'http://127.0.0.1:{self.server.server_port}',f'http://localhost:{self.server.server_port}'):
                    self.send({'error':'Cross-origin control is not allowed'},403);return
                if self.headers.get('Content-Type','').split(';')[0]!='application/json':
                    self.send({'error':'JSON required'},415);return
                length=int(self.headers.get('Content-Length','0'))
                if not 0<=length<=64000: self.send({'error':'Body too large'},413);return
                data=json.loads(self.rfile.read(length) or b'{}');path=urlparse(self.path).path
                if path=='/api/coverage/configure': self.send(manager.configure(data))
                elif path=='/api/coverage/follow-cli':manager.follow_cli=True;self.send(manager.state(True))
                elif path=='/api/coverage/start': self.send(manager.start())
                elif path=='/api/coverage/step': self.send(manager.start(single=True))
                elif path=='/api/coverage/pause': manager.pause=True;self.send({'ok':True})
                elif path=='/api/coverage/stop': self.send(manager.halt())
                elif path=='/api/coverage/live': self.send(manager.live(data))
                elif path=='/api/coverage/land':
                    if manager.active():raise ValueError('Stop the mission before landing')
                    if not manager.mission.adapter:raise ValueError('No live flight controller')
                    result=manager.mission.adapter.land();self.send({'ok':True,'landing':result})
                elif path=='/api/coverage/compare': self.send(manager.compare())
                elif path=='/api/coverage/search-compare': self.send(manager.compare(search=True))
                else: self.send({'error':'Not found'},404)
            except Exception as exc: self.send({'error':str(exc)},400)

        def log_message(self,fmt,*args): pass
    class CoverageHTTPServer(ThreadingHTTPServer):
        # Native imagery loads many tiles alongside live-state requests. The
        # default five-connection backlog can drop an otherwise healthy fetch.
        request_queue_size=64
    server=CoverageHTTPServer(('127.0.0.1',port),Handler);server.manager=manager;return server

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=8770);args=parser.parse_args()
    server=create_server(args.port)
    print(f'Coverage console: http://127.0.0.1:{args.port}',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: server.manager.stop=True
    finally: server.server_close()
