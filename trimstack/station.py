"""Single-cell simulation console. Access on the loopback or the team's tailnet only."""
import argparse,ipaddress,threading,subprocess,sys,json,re,mimetypes,shutil,time,os,uuid
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit,parse_qs
from datetime import datetime,timezone
from .job import ROOT,STORE,read,save,utc,Inventory,verify,revision,sha
from .replay import CAMERAS
from .inhand_calibration import check_calibration
from . import transfer_view as tv
from . import bench_view as bv
from .replay_offline import REPLAY_ROOT,matches as replay_matches

WEB=Path(__file__).with_name('web')
LOCK=threading.Lock()
ACTIVE=None
CATALOG=[]
ORDER=Inventory()
VALIDATED_SLOTS={'S%d'%i for i in range(13,25)}  # gate-1 confirmatory slots (S13-S24)
TRANSFER_SLOTS=tv.transfer_slots(ORDER)  # part1 sources that resolve to D01 (derived from the Inventory)
TRANSFER_DIR=Path(__file__).resolve().parents[1]  # working directory of the transfer child (contains the trimstack package)
# Read-only run stores (development). Colon-separated directories; never written by the station.
EXTRA=[Path(p).resolve() for p in os.environ.get('TRIM_EXTRA_RUNS','').split(os.pathsep) if p.strip()]
DEV_LIMIT=80                                  # newest development runs listed per mode (transfer, shelf regrasp, pickup, ...)
DEV_CACHE={'t':-1e9,'items':[]}
DEV_ALL_CACHE={'t':-1e9,'items':[]}          # every development run (full history, all=1), same 30 s cache
SUMMARY_CACHE={'t':-1e9,'value':None}
BENCH=bv.Scanner()                          # placement bench milestone files in the development stores (read only)
REV=revision()[:8]
ID=re.compile('[a-zA-Z0-9_-]{1,65}')
def valid(name):
    if not isinstance(name,str) or not ID.fullmatch(name):raise ValueError('Invalid run ID')
    return STORE/name

def locate(name):
    """Run folder and its store. The primary store wins; development stores are read only."""
    if not isinstance(name,str) or not ID.fullmatch(name):raise ValueError('Invalid run ID')
    if (STORE/name/'state.json').is_file():return STORE/name,'station'
    for root in EXTRA:
        if (root/name/'state.json').is_file():return root/name,'development'
    return None,None

def replay_folder(name,folder):
    """Where the player media of a run is: the run folder if it has its own movies, else the offline replay store,
    but only a labelled replay rendered from this exact run folder and not older than its trajectory. Read only; never raises."""
    try:
        if (folder/'movies.json').is_file():return folder
        if REPLAY_ROOT.is_dir() and ID.fullmatch(name):
            p=REPLAY_ROOT/name/'movies.json'
            if p.is_file() and replay_matches(p,folder):return REPLAY_ROOT/name
    except (OSError,ValueError,TypeError,AttributeError):pass
    return folder

def optional(path):
    return read(path) if path.is_file() else {}

def run_mode(cfg):
    """Listing mode of a run: transfer, shelf_regrasp, unloaded, or the config mode (default pickup)."""
    if tv.is_transfer(cfg):return 'transfer'
    if cfg.get('shelf_regrasp'):return 'shelf_regrasp'
    return cfg.get('mode','pickup')

def row(f,store):
    s=read(f/'state.json');cfg=optional(f/'config.json')
    if not isinstance(s,dict) or not isinstance(cfg,dict):raise ValueError('unreadable run')
    replayed=replay_folder(f.name,f)!=f
    return dict(id=f.name,start=s.get('start',s.get('end','')),slot=cfg.get('slot','?'),
        status=s['state'],backend=cfg.get('backend','native'),videos=replayed or (f/'movies.json').exists(),**({'replay':True} if replayed else {}),
        stock=cfg.get('stock',False),reason=s.get('reason',''),depth=cfg.get('depth'),seed=cfg.get('seed',0),
        store=store,mode=run_mode(cfg),**({'check_run':bv.CHECK_LABEL} if bv.CHECK_TAG in f.name else {}),**loss_fields(f,s))

def loss_fields(f,s):
    """Part-loss fields of a run list row (read only). Never raises: a bad audit gives 'unknown'."""
    loss=tv.part_loss(f,s)
    return dict(lost_part=loss['lost_part'],lost_at_s=loss['lost_at_s'],lost_label=loss['label'])

def development_runs(full=False):
    """Newest runs of every mode in the development stores, cached for 30 s. Read only.
    Each mode keeps its own DEV_LIMIT newest runs (by state file time), so one mode cannot push out another;
    full=True keeps every run (full history, requested with all=1).
    Unreadable folders are skipped; a run ID already seen in an earlier store is listed once."""
    cache=DEV_ALL_CACHE if full else DEV_CACHE
    if EXTRA and time.monotonic()-cache['t']>30:
        groups={}
        seen=set()
        for root in EXTRA:
            for p in sorted(root.glob('*/config.json')):
                folder=p.parent
                try:
                    if not ID.fullmatch(folder.name) or folder.name in seen or not (folder/'state.json').is_file():continue
                    seen.add(folder.name)   # first store holding state.json wins, as in locate()
                    cfg=read(p)
                    if not isinstance(cfg,dict):continue
                    groups.setdefault(run_mode(cfg),[]).append(((folder/"state.json").stat().st_mtime,folder))
                except Exception:continue
        items=[]
        for found in groups.values():
            kept=0
            for _,folder in sorted(found,key=lambda t:t[0],reverse=True):
                if not full and kept>=DEV_LIMIT:break
                try:items.append(row(folder,'development'));kept+=1
                except Exception:continue
        cache.update(t=time.monotonic(),items=sorted(items,key=lambda r:str(r['start'] or ''),reverse=True))
    return cache['items']

def development_summary():
    if SUMMARY_CACHE['value'] is None or time.monotonic()-SUMMARY_CACHE['t']>60:
        folders=[p.parent for root in EXTRA for p in root.glob('*/config.json')]
        SUMMARY_CACHE.update(t=time.monotonic(),value=tv.summary(folders))
    return SUMMARY_CACHE['value']

def catalog_rows(full=False):
    items=[]
    for p in STORE.glob('*/state.json'):
        if not ID.fullmatch(p.parent.name):continue
        try:items.append(row(p.parent,'station'))
        except Exception:continue
    listed={r['id'] for r in items}
    # Primary runs first so the landing run is always a station run; development runs follow, tagged.
    return sorted(items,key=lambda r:str(r['start'] or ''),reverse=True)+[r for r in development_runs(full) if r['id'] not in listed]

def index():
    global CATALOG
    CATALOG=catalog_rows()

def bench_listing(full=False):
    try:return BENCH.rows(EXTRA,everything=full)
    except Exception:return dict(label=bv.LABEL,runs=[])

def write_control(f,value,filename='command'):
    temp=f/(filename+'.new')
    temp.write_text(value)
    temp.replace(f/filename)

def worker(f,args,env=None,cwd=None):
    global ACTIVE
    try:
        with (f/'station.log').open('ab') as log:
            rc=subprocess.call([sys.executable,'-B','-m','trimstack.runner',f.name],stdout=log,stderr=log,env=env,cwd=cwd)
        if rc:raise RuntimeError('Simulation stopped unexpectedly. See station log.')
    except Exception as exc:
        s=optional(f/'state.json')
        if s.get('state')!='error':
            s.update(state='error',reason=str(exc),end=utc());save(f/'state.json',s)
    finally:
        with LOCK:
            ACTIVE=None
            index()
    if (f/'trajectory.npz').exists():
        with (f/'station.log').open('ab') as log:
            subprocess.call([sys.executable,'-B','-m','trimstack.record','--blend',f.name],stdout=log,stderr=log)
        index()

# Unloaded-loop profiles. 'standard' keeps the previous station command unchanged.
# 'tagboard_v2' is the exact configuration of the pre-registered held-out test (start_check_v2_plan.md, seeds 3220-3299:
# 60/80 full loops, Wilson 0.65-0.83): rack AprilTag board + start-check v2, gate solver, turn offset, head-camera error model.
LOOP_PROFILES={'standard':[],
               'tagboard_v2':['--solver','stick','--turn-offset','0.04','--sensor-error','--tag-board','--start-check-v2']}

def loop_worker(f,seed,profile='standard'):
    global ACTIVE
    try:
        with (f/'station.log').open('ab') as log:
            rc=subprocess.call([sys.executable,'-B','-m','trimstack.navigation','--out',str(f/'mission'),'--seed',str(seed)]+LOOP_PROFILES[profile],
                cwd=str(Path(__file__).resolve().parents[1]),stdout=log,stderr=log)
        if rc:raise RuntimeError('Unloaded loop stopped unexpectedly. See station log.')
        res=read(f/'mission'/'result.json')
        legs=res['legs']
        ok=len(legs)==3 and all(legs[k]['success'] for k in legs) and res.get('full_loop_s') is not None
        failed=[k for k in legs if not legs[k]['success']]
        s=read(f/'state.json')
        s.update(state='complete' if ok else 'error',phase='Loop complete' if ok else 'Loop failed',
                 seconds=float(res.get('sim_s') or 0),end=utc(),
                 reason='' if ok else (res.get('controller_reason') or 'failed leg: '+', '.join(failed)),
                 loop=dict(full_loop_s=res.get('full_loop_s'),legs=legs))
        save(f/'state.json',s)
    except Exception as exc:
        s=optional(f/'state.json')
        if s.get('state') not in ('complete','error'):
            s.update(state='error',reason=str(exc),end=utc());save(f/'state.json',s)
    finally:
        with LOCK:
            ACTIVE=None
            index()

def start_unloaded(data):
    global ACTIVE
    if ACTIVE:raise ValueError('Another trial is running')
    if shutil.disk_usage(STORE).free<10*1024**3:raise ValueError('Free disk space is low. Archive completed runs first.')
    seed=int(data.get('seed',0))
    if not 0<=seed<10000000:raise ValueError('Choose a seed from 0 to 9999999')
    profile=data.get('loop_profile','standard')
    if profile not in LOOP_PROFILES:raise ValueError('Unknown loop profile')
    name=datetime.now(timezone.utc).strftime('cell-%Y%m%dT%H%M%S-')+uuid.uuid4().hex[:6]
    f=valid(name);f.mkdir()
    save(f/'state.json',dict(id=name,state='starting',start=utc(),order={},phase='Starting unloaded loop',seconds=0.,backend='native'))
    save(f/'config.json',dict(slot='UNLOADED',mode='unloaded',label='Unloaded rack-to-rack loop (no part)'+(', rack tag board + start-check v2' if profile=='tagboard_v2' else ''),backend='native',
        seed=seed,loop_profile=profile,loop_args=LOOP_PROFILES[profile],depth=True,stock=True,walk=False,port=PORT))
    ACTIVE=name
    save(f/'state.json',dict(id=name,state='running',start=utc(),order={},phase='Unloaded loop running',seconds=0.,backend='native'))
    threading.Thread(target=loop_worker,args=(f,seed,profile),daemon=True).start()
    index()
    return {'active':ACTIVE}

def transfer_calibration():
    """Stable copy of the per-shift calibration, named by env (never in the repo). Refused unless it passes its QA."""
    p=os.environ.get('TRIM_TRANSFER_CALIBRATION','')
    if not p:raise ValueError('Loaded transfer is not configured on this station')
    path=Path(p)
    if not path.is_file():raise ValueError('Transfer calibration file is missing')
    return check_calibration(read(path)),sha(path)

def transfer_info():
    try:
        transfer_calibration();ok,message=True,'Ready'
    except Exception as exc:ok,message=False,str(exc) or 'Calibration cannot be read'
    summary=development_summary()
    return dict(label=tv.LABEL,available=ok,message=message,banner=tv.BANNER,slots=TRANSFER_SLOTS,
        summary=summary,summary_text=tv.summary_text(summary))

def start_transfer(data):
    global ACTIVE
    if ACTIVE:raise ValueError('Another trial is running')
    if shutil.disk_usage(STORE).free<10*1024**3:raise ValueError('Free disk space is low. Archive completed runs first.')
    slot=data.get('slot','')
    if slot not in TRANSFER_SLOTS:raise ValueError('Loaded transfer is available on '+', '.join(TRANSFER_SLOTS)+' only')
    if data.get('backend','native')!='native':raise ValueError('Loaded transfer runs on MuJoCo CPU only')
    if data.get('walk') is True:raise ValueError('Loaded transfer has no walking approach')
    seed=int(data.get('seed',0))
    if not 0<=seed<10000000:raise ValueError('Choose a seed from 0 to 9999999')
    camera=data.get('camera','overview')
    if camera not in CAMERAS:raise ValueError('Unknown camera')
    calibration,cal_sha=transfer_calibration()
    order=ORDER.next(slot)
    if order['destination']!=tv.DEST:raise ValueError('Loaded transfer needs destination '+tv.DEST)
    name=datetime.now(timezone.utc).strftime('cell-%Y%m%dT%H%M%S-')+uuid.uuid4().hex[:6]
    f=valid(name);f.mkdir()
    save(f/'state.json',dict(id=name,state='starting',start=utc(),order=order,phase='Loading workcell',seconds=0.,backend='native'))
    save(f/'inhand_calibration.json',calibration)
    args=dict(tv.transfer_config(slot,seed),port=PORT,mode='transfer',label=tv.LABEL,calibration_sha=cal_sha,knobs=dict(tv.KNOBS))
    save(f/'config.json',args)
    write_control(f,camera,'camera')
    ACTIVE=name
    env=tv.transfer_env(os.environ,f/'dest_log.json')
    threading.Thread(target=worker,args=(f,args,env,str(TRANSFER_DIR)),daemon=True).start()
    index()
    return {'active':ACTIVE}

def action(data):
    global ACTIVE
    with LOCK:
        act=data['action']
        if act=='start' and data.get('mode')=='unloaded':
            return start_unloaded(data)
        if act=='start' and data.get('mode')=='transfer':
            return start_transfer(data)
        if act=='start':
            if ACTIVE:raise ValueError('Another trial is running')
            if shutil.disk_usage(STORE).free<10*1024**3:raise ValueError('Free disk space is low. Archive completed runs first.')
            slot=data.get('slot','')
            order=ORDER.next(slot)
            backend=data.get('backend','native')
            if backend not in ('native','warp'):raise ValueError('Choose a physics engine')
            seed=int(data.get('seed',0))
            if not 0<=seed<10000000:raise ValueError('Choose a seed from 0 to 9999999')
            camera=data.get('camera','overview')
            if camera not in CAMERAS:raise ValueError('Unknown camera')
            walk=data.get('walk') is True
            if walk and slot!='S13':raise ValueError('Walking approach available on S13 only')
            args=dict(slot=slot,backend=backend,seed=seed,depth=True,profile='standard',stock=True,walk=walk)
            # Validated part1 settings (gate 1, native, S13-S24). Explicit config, not env knobs.
            # Loaded carry is not enabled here; walk and other slots keep their previous defaults.
            if not walk and backend=='native' and slot in VALIDATED_SLOTS:
                args.update(solver='stick',index_clear=0.005,relook=True,relook_max=2)
            name=datetime.now(timezone.utc).strftime('cell-%Y%m%dT%H%M%S-')+uuid.uuid4().hex[:6]
            f=valid(name);f.mkdir()
            save(f/'state.json',dict(id=name,state='starting',start=utc(),order=order,phase='Loading workcell',seconds=0.,backend=backend))
            args['port']=PORT
            save(f/'config.json',args)
            write_control(f,camera,'camera')
            ACTIVE=name
            threading.Thread(target=worker,args=(f,args),daemon=True).start()
            index()
        elif act in ('pause','run','stop','view'):
            if not ACTIVE or ACTIVE!=data.get('id'):raise ValueError('This trial has already ended')
            f=valid(ACTIVE)
            if optional(f/'config.json').get('mode')=='unloaded':raise ValueError('Not available for the unloaded loop')
            if act=='view':
                if data['camera'] not in CAMERAS:raise ValueError('Camera unavailable')
                write_control(f,data['camera'],'camera')
            else:
                if (f/'command').exists() and (f/'command').read_text()=='stop':raise ValueError('Stop already requested')
                write_control(f,act)
            with (f/'requests.jsonl').open('a') as log:print(json.dumps(dict(t=utc(),action=act)),file=log)
        else:raise ValueError('Unknown command')
        return {'active':ACTIVE}
class Server(ThreadingHTTPServer):
    daemon_threads=True
    allow_reuse_address=True
    request_queue_size=64
    def handle_error(self,request,client_address):
        if not isinstance(sys.exc_info()[1],(BrokenPipeError,ConnectionResetError)):super().handle_error(request,client_address)
class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def host_ok(self):
        return self.headers.get('Host')==self.server.authority
    def headers_for(self,code,mime,length):
        self.send_response(code)
        self.send_header('Content-Type',mime);self.send_header('Content-Length',str(length))
        self.send_header('Cache-Control','no-store' if mime!='video/mp4' else 'private, max-age=7200')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
        self.send_header('Referrer-Policy','no-referrer')
    def json(self,payload,code=200):
        buf=json.dumps(payload,allow_nan=False).encode()
        self.headers_for(code,'application/json',len(buf));self.end_headers()
        if self.command!='HEAD':self.wfile.write(buf)
    def file(self,p):
        if not p.is_file():return self.send_error(404)
        with p.open('rb') as stream:
            length=os.fstat(stream.fileno()).st_size
            start,end=0,length-1
            spec=self.headers.get('Range')
            if spec:
                rg=re.fullmatch(r'bytes=(\d*)-(\d*)',spec)
                if not rg or not any(rg.groups()):return self.send_error(416)
                a,b=rg.groups()
                if not a:start=max(0,length-int(b))
                else:start=int(a);end=min(end,int(b)) if b else end
                if start>end:return self.send_error(416)
            size=end-start+1
            self.headers_for(206 if spec else 200,mimetypes.guess_type(str(p))[0] or 'application/octet-stream',size)
            self.send_header('Accept-Ranges','bytes')
            if spec:self.send_header('Content-Range',f'bytes {start}-{end}/{length}')
            self.end_headers()
            if self.command=='HEAD':return
            stream.seek(start)
            while size:
                buf=stream.read(min(262144,size))
                if not buf:break
                self.wfile.write(buf);size-=len(buf)
    def do_POST(self):
        if self.path!='/control' or not self.host_ok():return self.send_error(403)
        if self.headers.get('Origin','http://'+self.server.authority)!='http://'+self.server.authority:return self.send_error(403)
        if self.headers.get_content_type()!='application/json':return self.send_error(415)
        try:
            size=int(self.headers.get('Content-Length',0))
            if not 0<size<=2048:raise ValueError('Bad command length')
            data=json.loads(self.rfile.read(size))
            if not isinstance(data,dict):raise ValueError('Bad command')
            self.json(action(data))
        except (KeyError,TypeError,ValueError) as e:self.json(dict(error=str(e)),409)
    def do_HEAD(self):self.do_GET()
    def do_GET(self):
        if not self.host_ok():return self.send_error(403)
        url=urlsplit(self.path);path=url.path
        if path=='/favicon.ico':self.send_response(204);self.end_headers();return
        if path in ('/whole-body-old','/whole-body-old/'):
            # Keep legacy root-relative assets and API requests on their own server.
            self.send_response(302)
            self.send_header('Location', self.server.archive + ('?' + url.query if url.query else ''))
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length','0')
            self.end_headers()
            return
        if path in ('/','/whole-body','/whole-body/'):return self.file(WEB/'index.html')
        if path in ('/style.css','/app.js'):return self.file(WEB/path[1:])
        if path=='/health':return self.json(dict(service='trimstack',revision=REV,active=ACTIVE,manifest=self.server.manifest))
        if path=='/results':
            return self.json(optional(STORE/'public_report.json'))
        if path=='/catalog':
            full=parse_qs(url.query).get('all',['0'])[0]=='1'
            if full:runs=catalog_rows(True)
            else:
                index();runs=CATALOG
            extra=dict(total=len(runs)) if full else {}
            return self.json(dict(runs=runs,active=ACTIVE,cameras=CAMERAS,revision=REV,
                orders=[ORDER.next(x) for x in sorted(ORDER.available)],archive='/whole-body-old',review=self.server.review,
                transfer=transfer_info(),bench=bench_listing(full),**extra))
        if path in ('/state','/api/whole-body'):
            primary=next((r['id'] for r in CATALOG if r.get('store')=='station'),'')
            name=parse_qs(url.query).get('id',[None])[0] or ACTIVE or primary
            if not name:return self.json({'active':ACTIVE})
            if not ID.fullmatch(name):return self.send_error(404)
            f,store=locate(name)
            if f is None:return self.send_error(404)
            cfg=optional(f/'config.json')
            mf=replay_folder(name,f)
            payload=dict(active=ACTIVE,trial=read(f/'state.json'),cfg=cfg,store=store,
                        movies=optional(mf/'movies.json'),encoding=optional(f/'encoding.json'),blend=(f/'blender.png').exists(),
                        stills=[c for c in CAMERAS if (f/(c+'.jpg')).is_file() or (c=='g1_head_rgb' and (f/'head.jpg').is_file())])
            payload['part_loss']=tv.part_loss(f,payload['trial'])
            if tv.is_transfer(cfg):
                try:payload['transfer']=tv.phases(f)
                except Exception as exc:payload['transfer']=dict(phases=[],error=str(exc))
            return self.json(payload)
        m=re.fullmatch(r'/media/([a-zA-Z0-9_-]{1,65})/([a-z_0-9]+)\.(mp4|jpg|png)',path)
        if m:
            key,cam,ext=m.groups()
            folder,_=locate(key)
            if folder is None:return self.send_error(404)
            if ext=='png' and cam=='blender':return self.file(folder/'blender.png')
            if cam not in CAMERAS:return self.send_error(404)
            if ext=='mp4':return self.file(replay_folder(key,folder)/'movies'/(cam+'.mp4'))
            if ext=='jpg':
                p=folder/(cam+'.jpg')
                if not p.is_file() and cam=='g1_head_rgb':p=folder/'head.jpg'
                if not p.is_file():self.send_response(204);self.end_headers();return
                return self.file(p)
        return self.send_error(404)
def main():
    global PORT
    parser=argparse.ArgumentParser()
    parser.add_argument('--bind',default='127.0.0.1');parser.add_argument('--port',type=int,default=8870)
    a=parser.parse_args()
    if a.bind!='127.0.0.1' and ipaddress.ip_address(a.bind) not in ipaddress.ip_network('100.64.0.0/10'):
        raise ValueError('Simulation is private to the team')
    PORT=a.port
    if any(p==STORE.resolve() or p.is_relative_to(STORE.resolve()) or STORE.resolve().is_relative_to(p) for p in EXTRA):
        raise SystemExit('TRIM_EXTRA_RUNS must not overlap TRIM_RUNS')
    STORE.mkdir(exist_ok=True)
    manifest=verify()
    # Only one instance at a given port may recover runs from that port.
    # Recover only UI runs we own after an interruption. Never overwrite a completed audit.
    for f in STORE.glob('cell-*/state.json'):
        s=read(f)
        if optional(f.parent/'config.json').get('port')!=a.port:continue
        if s['state'] in ('starting','running','paused') and not (f.parent/'audit.json').exists():
            s.update(state='error',reason='Service interrupted',end=utc());save(f,s)
    index()
    server=Server((a.bind,a.port),Handler);server.authority=f'{a.bind}:{a.port}'
    server.archive=f'http://{a.bind}:8771/whole-body'
    server.review=f'http://{a.bind}:8786/review/'
    server.manifest=manifest
    print('Simulation only',server.authority,REV,flush=True)
    server.serve_forever()
if __name__=='__main__':
    for knob in ('TRIM_PRESHAPE_DEV','TRIM_PAD_STOP_DEV','TRIM_PAD_MODE','TRIM_OBS_ONLY','TRIM_RELOOK','TRIM_INDEX_CLEAR_DEV'):
        if os.environ.get(knob,'0') not in ('','0'):
            raise SystemExit('Refusing to serve: '+knob+' is a dev-only knob and must be unset on the station')
    main()
