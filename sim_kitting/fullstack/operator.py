"""One operator command starts a fresh, fully dynamic G1 experiment."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import base64
import io
import gzip
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import threading
import time
import uuid

from .camera_feed import DEFAULT_VIEWS, ROLES, VIEWS, SpeedMeter, publish_frames, write_json
from .solver_capacity import SolverCapacityError, validate_capacity
from .run_archive import append_records, lifecycle, worker_active

NISSAN_FAMILIES=('lh_upper_b_pillar','upper_hatch_finisher','back_door_finisher')
PARTS = ('air_duct','a_pillar_trim','sill_trim','ribbed_cover')
ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
ACTIVE = {'starting','running','pausing','paused','stopping'}


class WholeBodyConsole:
    def __init__(self, state_dir, shared_directory=None):
        self.shared=shared_directory is not None
        self.directory = Path(shared_directory) if self.shared else Path(state_dir) / 'whole-body'
        self.directory.mkdir(parents=True,exist_ok=True)
        self.lock = threading.RLock()
        self.changed = threading.Condition(self.lock)
        self.views = dict(DEFAULT_VIEWS)
        self.viewers = {}
        self.worker_views = {}
        self.cameras = {}
        self.camera_sequence = 0
        self.arrivals = {}
        self.process = None
        self.frame = b''
        self.eye = b''
        self.blender=os.environ.get('R2R_BLENDER_PYTHON')
        self.renders=ThreadPoolExecutor(max_workers=1,thread_name_prefix='operator-film')
        self.state = {'status':'idle', 'phase':'ready', 'seconds':0, 'frame_number':0}
        previous = sorted(self.directory.glob('[0-9a-f]'*32 + '.json'), key=lambda path: path.stat().st_mtime, reverse=True)
        for path in previous:
            try:
                last = json.loads(path.read_text())
            except (ValueError, OSError):
                continue
            if last.get('id') != path.stem:
                continue
            if last.get('status') in ACTIVE:
                self.state.update(last)
                self._recover_worker()
                break
            if last.get('status') in {'placed','failed','canceled','error','interrupted'}:
                self.state.update(last)
                break
        self.native_python=os.environ.get('R2R_NATIVE_PYTHON',sys.executable)
        self.commands = {}
        self.remote=None
        self.gpu_blender=os.environ.get('R2R_GPU_BLENDER_PYTHON')
        self.render_device=os.environ.get('R2R_RENDER_DEVICE','RTX 5090')
        if os.environ.get('R2R_WARP_SSH') and os.environ.get('R2R_WARP_PROJECT'):
            alias=os.environ['R2R_WARP_SSH']
            remote_path=shlex.quote(os.environ['R2R_WARP_PROJECT'])
            self.remote=(alias,os.environ['R2R_WARP_PROJECT'])
            render_env=' R2R_GPU_BLENDER_PYTHON='+shlex.quote(self.gpu_blender) if self.gpu_blender else ''
            render_env+=' R2R_RENDER_DEVICE='+shlex.quote(self.render_device)
            for key in ('R2R_WORKCELL_STEP_MS','R2R_WORKCELL_PACE'):
                if key in os.environ:render_env+=' '+key+'='+shlex.quote(os.environ[key])
            self.commands['warp']=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=6',alias,
                                  f'cd {remote_path} && exec env MUJOCO_GL=egl{render_env} venv/bin/python -u -m sim_kitting.fullstack.operator --worker']
        elif os.environ.get('R2R_WARP_PYTHON'):
            self.commands['warp']=[os.environ['R2R_WARP_PYTHON'],'-u','-m','sim_kitting.fullstack.operator','--worker']

        self.gaits={key:['unitree'] for key in self.commands}
        cache=HERE/'.sonic-models'
        if 'warp' in self.gaits and (os.environ.get('R2R_WARP_SONIC')=='1' or (not os.environ.get('R2R_WARP_SSH') and (cache/'planner_sonic.onnx').is_file())):
            self.gaits['warp']=['sonic-aisle','sonic','unitree']

    def update_worker_views(self):
        run=self.state.get('id')
        requested={role:view if self.viewers.get((run,role,view),0)>0 else 'off' for role,view in self.views.items()}
        proc=self.process
        if proc and proc.poll() is None and requested!=self.worker_views:
            try:
                proc.stdin.write(json.dumps({'views':requested})+'\n')
                proc.stdin.flush()
                self.worker_views=requested
            except (BrokenPipeError,OSError):
                pass

    def subscribe(self,run,role,view,delta):
        with self.changed:
            key=(run,role,view)
            count=max(0,self.viewers.get(key,0)+delta)
            if count:self.viewers[key]=count
            else:self.viewers.pop(key,None)
            self.update_worker_views()

    def measure_delivery(self,role,info):
        now=time.monotonic()
        arrivals=self.arrivals.setdefault(role,deque(maxlen=150))
        arrivals.append(now)
        while len(arrivals)>2 and now-arrivals[0]>5.:arrivals.popleft()
        if len(arrivals)>1:
            info['received_fps']=round((len(arrivals)-1)/max(now-arrivals[0],.0001),2)

    def _recover_worker(self):
        if self.process is not None or self.state.get('status') not in ACTIVE:
            return
        run=self.state['id']
        folder=self.directory/run
        try:
            packet=json.loads((folder/'watch-state.json').read_text())
        except (OSError,ValueError):
            packet={}
        if packet.get('id')==run:
            self.state.update(packet)
        if self.state['status'] in ACTIVE:
            if worker_active(folder):
                return
            self.state.update(status='interrupted',reason='The station restarted before the worker reported a final result.')
        if folder.is_dir():
            lifecycle(folder,self.state['status'],reason=self.state.get('reason'),sim_seconds=self.state.get('seconds'))
        write_json(self.directory/(run+'.json'),self.state)

    def snapshot(self):
        with self.lock:
            self._recover_worker()
            result=dict(self.state)
            if result.get('id'):
                folder=self.directory/result['id']
                if (folder/'film-views.json').is_file() or (folder/'recordings/film-views.json').is_file():
                    result.update(render='ready',film='/api/whole-body/video/'+result['id']+'/wide',multiple_views=True)
                elif (folder/'film.mp4').is_file():
                    result.update(render='ready',film='/api/whole-body/film/'+result['id'])
                elif (folder/'film.error').is_file():
                    result['render']='failed'
            return {**result,'team_station':self.shared,'backends':list(self.commands),'gaits':self.gaits,'camera_protocol':2,
                    'views':dict(self.views),'cameras':{role: info for role, (_,info,_) in self.cameras.items()}}

    def command(self, body):
        op=body.get('action')
        with self.lock:
            if op in ('pause','resume','cancel') and body.get('run_id',self.state.get('id'))!=self.state.get('id'):
                raise ValueError('A different order is on the station. Refresh before using the controls.')
            if op=='view':
                role,view=body.get('role'),body.get('view')
                if role not in ROLES or view not in VIEWS:
                    raise ValueError('Choose a listed camera.')
                self.views[role]=view
                self.update_worker_views()
                self.changed.notify_all()
            elif op=='start':
                self._recover_worker()
                if self.state['status'] in ACTIVE:
                    raise ValueError('A transfer is already active.')
                if self.shared:
                    from .interactive_budget import live_orders_active
                    if live_orders_active():raise ValueError('Another work order is running on this workstation.')
                mode=body.get('mode','single')
                count=body.get('count',3 if mode=='batch' else 1)
                if mode not in ('batch','single') or type(count) is not int or (mode=='batch' and count not in (3,9,15)) or (mode=='single' and count!=1):
                    raise ValueError('Choose one part, three parts, nine parts or the 15-piece shipment.')
                part=body.get('part','lh_upper_b_pillar')
                seed=body.get('seed',0);src=body.get('source',7);dst=body.get('target',7)
                backend=body.get('backend','warp' if 'warp' in self.commands else 'native')
                if type(seed) is not int or not 0<=seed<2**32 or backend not in self.commands:
                    raise ValueError('Choose a listed physics engine and nonnegative 32-bit seed.')
                if mode=='single':
                    if part not in (*NISSAN_FAMILIES,*PARTS):
                        raise ValueError('Choose a listed part.')
                    limit=15 if part in NISSAN_FAMILIES else 3
                    if any(type(x) is not int or x not in range(limit) for x in (src,dst)):
                        raise ValueError('Choose a source and destination cell in the rack.')
                    if part in NISSAN_FAMILIES and (NISSAN_FAMILIES[2],NISSAN_FAMILIES[0],NISSAN_FAMILIES[1])[src%3]!=part:
                        raise ValueError('That supplier cell contains a different part.')
                gait=body.get('gait',self.gaits[backend][0])
                if gait not in self.gaits[backend]:
                    raise ValueError('This locomotion controller is unavailable on the selected worker.')
                order={'mode':mode,'count':count,'gait':gait,'part':part,'seed':seed,'source':src,'target':dst,'backend':backend}
                capacity=body.get('solver_capacity','full')
                validate_capacity(capacity,compact_cuda=backend=='warp' and (mode=='batch' or part in NISSAN_FAMILIES))
                order['solver_capacity']=capacity
                profile=body.get('profile','baseline')
                if profile not in ('baseline','back-door-prototype'):
                    raise ValueError('Choose a listed handling profile.')
                if profile=='back-door-prototype':
                    if (mode,part,src,dst)!=('single','back_door_finisher',6,6):
                        raise ValueError('The back-door prototype uses the finisher in S07 and receiver D07.')
                    order['profile']=profile
                run=uuid.uuid4().hex
                folder=self.directory/run
                folder.mkdir()
                started=time.time()
                write_json(folder/'request.json',dict(id=run,order=order,started_at=started))
                self.state={'id':run,'order':order,'started_at':started,'status':'starting','phase':'initializing','seconds':0.,'frame_number':0,'events':[]}
                write_json(self.directory/(run+'.json'),self.state)
                lifecycle(folder,'starting',action='start',sim_seconds=0.)
                try:
                    with (folder/'worker.log').open('ab') as log:
                        proc=subprocess.Popen(self.commands[backend],cwd=ROOT,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1)
                except OSError as exc:
                    self.state.update(status='error',reason=f'Worker launch failed: {exc}')
                    lifecycle(folder,'error',reason=self.state['reason'])
                    write_json(self.directory/(run+'.json'),self.state)
                    raise ValueError(self.state['reason']) from exc
                self.process=proc
                self.frame=b''
                self.eye=b''
                self.cameras.clear()
                self.worker_views={}
                self.arrivals.clear()
                self.changed.notify_all()
                threading.Thread(target=self._monitor,args=(proc,run),daemon=True).start()
                try:
                    proc.stdin.write(json.dumps({**order,'run_id':run,'views':{role:'off' for role in ROLES}})+'\n');proc.stdin.flush()
                except (OSError,ValueError) as exc:
                    proc.terminate()
                    raise ValueError('The worker stopped before accepting the recorded order.') from exc
            elif op in ('pause','resume','cancel'):
                valid={'pause':('running',),'resume':('paused',),'cancel':tuple(ACTIVE-{'stopping'})}
                if self.state['status'] not in valid[op] or self.process is None:
                    raise ValueError('That control is unavailable in the current state.')
                self.process.stdin.write(op+'\n');self.process.stdin.flush()
                self.state['status']={'pause':'pausing','resume':'running','cancel':'stopping'}[op]
                lifecycle(self.directory/self.state['id'],self.state['status'],action=op,sim_seconds=self.state.get('seconds'))
                write_json(self.directory/(self.state['id']+'.json'),self.state)
            else:
                raise ValueError('Unknown whole-body command.')
            return self.snapshot()

    def _monitor(self,proc,run):
        errlines=[]
        folder=self.directory/run
        mirror=self.remote or folder.resolve()!=(ROOT/'.operator-runs'/run).resolve()
        written_status='starting'
        last_saved=0.
        try:
            for line in proc.stdout:
                if not line.startswith('R2R '):
                    with (folder/'worker.log').open('a') as log:log.write(line)
                    errlines=(errlines+[line.strip()])[-3:]
                    continue
                msg=json.loads(line[4:])
                history=msg.pop('controller_history',None)
                if history and mirror:
                    append_records(folder/'controller-events.jsonl',history)
                if not msg:continue
                role=msg.pop('camera',None)
                if role in ROLES:
                    img=base64.b64decode(msg['image'])
                    with self.changed:
                        if self.state.get('id')==run:
                            self.camera_sequence+=1
                            info=msg['camera_info']
                            self.measure_delivery(role,info)
                            self.cameras[role]=(img,info,self.camera_sequence)
                            if role=='operator':
                                self.frame=img
                                self.state['frame_number']+=1
                                self.state['visual']=info
                            self.changed.notify_all()
                    continue
                frame=msg.pop('jpeg',None)
                eye=msg.pop('eye',None)
                trace=msg.pop('trace',None)
                if trace:
                    folder=self.directory/run
                    folder.mkdir(exist_ok=True)
                    data=base64.b64decode(trace)
                    scene=gzip.decompress(base64.b64decode(msg.pop('scene'))).decode()
                    msg['result']['trajectory_sha256']=hashlib.sha256(data).hexdigest()
                    if mirror:
                        stage=folder/'trajectory.incoming'
                        stage.write_bytes(data)
                        stage.replace(folder/'trajectory.npz')
                        stage=folder/'scene.incoming'
                        stage.write_text(scene)
                        stage.replace(folder/'scene.xml')
                    write_json(folder/'summary.json',msg['result'])
                    if self.gpu_blender:
                        msg['render']='rendering'
                        self.renders.submit(self._render,folder)

                with self.lock:
                    if self.state.get('id')!=run:
                        continue
                    if self.state.get('status') in ('stopping','pausing') and msg.get('status')=='running':
                        msg.pop('status')
                    self.state.update(msg)
                    status=self.state['status']
                    now=time.monotonic()
                    if status!=written_status:
                        lifecycle(folder,status,reason=msg.get('reason'),sim_seconds=self.state.get('seconds'))
                    if status!=written_status or now-last_saved>=1.:
                        write_json(self.directory/(run+'.json'),self.state)
                        written_status,last_saved=status,now
                    if eye:
                        self.state['sensor_number']=self.state.get('sensor_number',0)+1
                        self.eye=base64.b64decode(eye)
                        self.camera_sequence+=1
                        info={'view':'eye','sim_s':msg.get('eye_seconds',msg.get('seconds')),'renderer':'G1 docking camera'}
                        self.measure_delivery('eye',info)
                        self.cameras['eye']=(self.eye,info,self.camera_sequence)
                        self.changed.notify_all()
                    if frame:
                        self.frame=base64.b64decode(frame)
                        self.state['frame_number']+=1
        except (ValueError,OSError) as exc:
            errlines.append(str(exc))
        finally:
            proc.stdout.close()
            proc.stdin.close()
            code=proc.wait()
            with self.lock:
                if self.state.get('id')==run:
                    if self.state['status'] in ACTIVE:
                        with (folder/'worker.log').open('rb') as log:
                            log.seek(0,os.SEEK_END)
                            log.seek(max(0,log.tell()-400))
                            detail=log.read().decode(errors='replace').strip()
                        self.state.update(status='error',reason=f'Worker exited ({code}). '+(detail or ' '.join(errlines)[-400:]))
                        lifecycle(folder,'error',reason=self.state['reason'],sim_seconds=self.state.get('seconds'))
                    write_json(self.directory/(run+'.json'),self.state)
                    self.process=None
                    self.changed.notify_all()

    def _render(self,folder):
        # The JSON manifest is the commit point. Publish it after every camera file arrives.
        from tempfile import TemporaryDirectory
        args=[self.gpu_blender,'-m','sim_kitting.fullstack.blender_recording']
        options=['--yield-to-live','--prefix','film','--width','960','--height','540','--fps','25','--device',self.render_device]
        names=['film-'+view+'.mp4' for view in VIEWS]+['film-views.json']
        try:
            with (folder/'render.log').open('a') as log, TemporaryDirectory(dir=folder) as temp:
                staging=Path(temp)
                if self.remote:
                    alias,project=self.remote
                    remote_job=project+'/.operator-runs/'+folder.name
                    remote_out=remote_job+'/recordings'
                    cmd=args+[remote_job,'--output-dir',remote_out,*options]
                    subprocess.run(['ssh','-T','-o','BatchMode=yes',alias,'cd '+shlex.quote(project)+' && '+shlex.join(cmd)],
                                   stdout=log,stderr=subprocess.STDOUT,check=True)
                    subprocess.run(['scp','-q',*[alias+':'+remote_out+'/'+name for name in names],str(staging)],
                                   check=True,stdout=log,stderr=subprocess.STDOUT)
                else:
                    archive=ROOT/'.operator-runs'/folder.name
                    subprocess.run(args+[str(archive),'--output-dir',str(staging),*options],cwd=ROOT,
                                   stdout=log,stderr=subprocess.STDOUT,check=True)
                for name in names:
                    if not (staging/name).stat().st_size:raise ValueError('Empty camera output')
                for name in names:(staging/name).replace(folder/name)
                (folder/'film.error').unlink(missing_ok=True)
        except (OSError,ValueError,subprocess.SubprocessError) as exc:
            (folder/'film.error').write_text(str(exc))

    def close(self):
        self.renders.shutdown(wait=False,cancel_futures=True)
        with self.lock:
            proc=self.process
            if proc and proc.poll() is None:
                try:
                    proc.stdin.write('cancel\n');proc.stdin.flush()
                except OSError:
                    pass


def worker():
    import cv2
    import fcntl
    import mujoco
    import numpy as np
    from .physics import RackJob

    cv2.setNumThreads(min(4,cv2.getNumThreads()))
    order=json.loads(sys.stdin.readline())
    import re
    run_id=order['run_id']
    if not re.fullmatch(r'[0-9a-f]{32}',run_id):raise ValueError('Invalid job ID')
    archive=ROOT/'.operator-runs'/run_id
    archive.mkdir(parents=True,exist_ok=True)
    if (archive/'watch-state.json').exists() or (archive/'trajectory.npz').exists():
        raise ValueError('This order already has a worker archive.')
    initial_request=archive/'request.json'
    public_order={k:v for k,v in order.items() if k not in ('views','run_id')}
    if initial_request.exists():
        request=json.loads(initial_request.read_text())
        if request.get('id')!=run_id or request.get('order')!=public_order:
            raise ValueError('Different order already owns this archive.')
    else:
        write_json(initial_request,dict(id=run_id,order=public_order,started_at=time.time()))
    # The web process may pre-create the folder before it launches this worker.
    # A second worker must never append to a previous simulation.
    worker_receipt=(archive/'worker-started.json').open('x')
    fcntl.flock(worker_receipt,fcntl.LOCK_EX|fcntl.LOCK_NB)
    json.dump({'pid':os.getpid(),'wall_time':time.time()},worker_receipt)
    worker_receipt.flush()
    from .interactive_budget import enter_live_order
    release_gpu=enter_live_order(run_id)
    write_json(archive/'view.json',{**DEFAULT_VIEWS,**order.get('views',{})})
    paused=threading.Event()
    cancel=threading.Event()
    cancel_reason='Canceled by operator'
    def commands():
        nonlocal cancel_reason
        # The order and subsequent commands share one buffered reader. A camera
        # selection can already be buffered alongside the first line at startup.
        for line in sys.stdin:
            raw=line.strip()
            if raw=='pause':paused.set()
            elif raw=='resume':paused.clear()
            elif raw=='cancel':
                cancel.set()
                return
            elif raw.startswith('{'):
                try:
                    views=json.loads(raw)['views']
                    if set(views)==set(ROLES) and all(v in (*VIEWS,'off') for v in views.values()):
                        write_json(archive/'view.json',views)
                except (ValueError,KeyError,TypeError):
                    continue
        cancel_reason='Station control connection closed'
        cancel.set()
    threading.Thread(target=commands,daemon=True).start()
    import signal
    def terminate(signum, _frame):
        nonlocal cancel_reason
        cancel_reason=f'Worker received {signal.Signals(signum).name}'
        cancel.set()
    signal.signal(signal.SIGTERM,terminate)
    output_lock=threading.Lock()
    def numpy_scalar(value):
        if isinstance(value,np.generic):return value.item()
        raise TypeError(f'Unsupported experiment data: {type(value).__name__}')
    watch={'id':run_id,'order':{k:v for k,v in order.items() if k not in ('views','run_id')},
           'started_at':time.time(),'status':'starting','phase':'initializing','seconds':0.}
    write_json(archive/'watch-state.json',watch)
    def emit(**values):
        if 'status' in values:
            watch.update({k:v for k,v in values.items() if k not in ('jpeg','eye','trace','scene','image')})
            watch['updated_at']=time.time()
            # The watch service reads state without access to the worker's control pipe.
            state_path=archive/'watch-state.json'
            staged=archive/'watch-state.pending'
            staged.write_text(json.dumps(watch,separators=(',',':'),default=numpy_scalar))
            staged.replace(state_path)
        with output_lock:
            try:print('R2R '+json.dumps(values,separators=(',',':'),default=numpy_scalar),flush=True)
            except BrokenPipeError:
                cancel.set()
    os.environ['R2R_HIGH_TAGS']='1'
    batch=order.get('mode')=='batch' or order['part'] in NISSAN_FAMILIES
    capacity=order.get('solver_capacity','full')
    validate_capacity(capacity,compact_cuda=batch and order['backend']=='warp')
    if batch:
        from .compact_job import CompactJob
        custom=[(order['source'],order['target'])] if order['mode']=='single' else None
        if custom is None:
            from .mounted_trial import GuardedMountedTrial
            sim=GuardedMountedTrial(count=order['count'], seed=order['seed'], fixture_set='pilot',
                                    seat_feedback=True, grasp_feedback=True, retry_free_turn=True,
                                    top_mount=True, housing=True)
        elif order.get('profile')=='back-door-prototype':
            from .loaded_departure import LoadedDeparture
            sim=LoadedDeparture(orders=custom,seed=order['seed'],fixture_set='pilot',
                                through_insertion=True,nose_pocket=True,seat_feedback=True,grasp_feedback=True)
        elif custom==[(8,8)] and order['part']=='upper_hatch_finisher':
            from .compact_trials import GuidedPocketTrial
            sim=GuidedPocketTrial(orders=custom, seed=order['seed'], fixture_set='pilot',
                                  nose_pocket=True, seat_feedback=True, grasp_feedback=True)
        else:
            sim=CompactJob(orders=custom,seed=order['seed'],count=order['count'])
        revised_exit=custom==[(7,7)] and order['part']=='lh_upper_b_pillar'
        if revised_exit:
            from .release_clearance import enable_pillar_clearance
            enable_pillar_clearance(sim)
    else:
        sim=RackJob(order['part'],order['source'],order['target'],order['seed'],use_navigation=True)
    step_ms=4.0 if order.get('profile')=='back-door-prototype' else float(os.environ.get('R2R_WORKCELL_STEP_MS',2))
    if step_ms not in (2,4):raise ValueError('Supported factory physics steps are 2 or 4 milliseconds.')
    sim.model.opt.timestep=step_ms/1000
    import xml.etree.ElementTree as ET
    tree=ET.fromstring(sim.xml)
    tree.find('option').set('timestep',str(sim.model.opt.timestep))
    sim.xml=ET.tostring(tree,encoding='unicode')
    gait=None
    if order['gait'] in ('sonic','sonic-aisle'):
        from .sonic_rack import SonicRackLocomotion
        from .sonic_transfer import AisleSonic
        gait=(AisleSonic if order['gait']=='sonic-aisle' else SonicRackLocomotion)(sim,HERE/'.sonic-models')
    device=None
    if order['backend']=='warp':
        from .factory_cycle import factory_engine
        cycle_factory=None
        if order.get('profile')=='back-door-prototype':
            from functools import partial
            from .contact_trace import ContactTraceCycle
            cycle_factory=partial(ContactTraceCycle,output=archive)
        device=factory_engine(sim,cycle_factory,solver_capacity=capacity)
        sim.step_fn=device
    (archive/'scene.xml').write_text(sim.xml)
    gpu_blender=os.environ.get('R2R_GPU_BLENDER_PYTHON')
    preview=None
    if gpu_blender and batch:
        with (archive/'preview.log').open('a') as log:
            preview=subprocess.Popen([gpu_blender,'-m','sim_kitting.fullstack.blender_live',str(archive),'--device',os.environ.get('R2R_RENDER_DEVICE','RTX 5090')],
                                      stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,cwd=ROOT)
    relay_stop=threading.Event()
    relay=threading.Thread(target=publish_frames,args=(archive,relay_stop,emit),daemon=True)
    relay.start()
    pose_stamp=telemetry_stamp=0.
    eye_frame=-1
    eye_dir=archive/'eye'
    eye_dir.mkdir()
    eye_index=(eye_dir/'frames.jsonl').open('w',buffering=1)
    last_eye_packet=None
    prev=None
    last=float(sim.data.time)
    times=[float(sim.data.time)];poses=[sim.data.qpos.copy()];controls=[sim.data.ctrl.copy()];phases=[sim.phase]
    units=[sim.part_name if batch else 'part']
    ordinals=[0]
    srcs=[sim.orders[0]['source'] if batch else order['source']]
    dsts=[sim.orders[0]['target'] if batch else order['target']]
    paced=os.environ.get('R2R_WORKCELL_PACE','1')=='1'
    deadline=time.monotonic()
    meter=SpeedMeter(float(sim.data.time))
    performance={}
    event_cursor={'motion':0,'batch':0}
    event_seq=0
    def capture_events():
        nonlocal event_seq
        rows=[]
        for source,entries in [('motion',sim.events),('batch',sim.batch_events if batch else [])]:
            start=event_cursor[source]
            for item in entries[start:]:
                row=dict(kind='controller',source_stream=source,sim_seconds=float(item.get('t',last)),
                         event=item.get('event',item.get('type',item.get('phase','controller'))),
                         phase=item.get('phase',sim.phase),payload=item,wall_time=time.time())
                rows.append(row)
            event_cursor[source]=len(entries)
        if prev!=sim.phase:
            rows.append(dict(kind='phase',phase=sim.phase,sim_seconds=last,source_stream='worker',wall_time=time.time()))
        rows.sort(key=lambda row:row['sim_seconds'])
        for row in rows:
            event_seq+=1
            row['seq']=event_seq
        if rows:
            append_records(archive/'controller-events.jsonl',rows)
            emit(controller_history=rows)
    checkpoint_index=0
    checkpoint_dir=archive/'trajectory-chunks'
    checkpoint_dir.mkdir()
    def checkpoint(force=False):
        nonlocal checkpoint_index
        if checkpoint_index>=len(times) or (not force and times[-1]-times[checkpoint_index]<1.):
            return
        start=checkpoint_index
        payload=dict(time=times[start:],qpos=poses[start:],ctrl=controls[start:],phase=phases[start:])
        if batch:
            payload.update(order_index=ordinals[start:],active_part=units[start:],source_slot=srcs[start:],target_slot=dsts[start:])
        path=checkpoint_dir/f'{start:09d}.npz'
        temporary=path.with_suffix('.partial')
        with temporary.open('wb') as file:np.savez_compressed(file,**payload)
        temporary.replace(path)
        checkpoint_index=len(times)
    try:
        fault=None
        capacity_failure=False
        try:
            while sim.status=='running' and not cancel.is_set():
                if paused.is_set():
                    emit(status='paused')
                    while paused.is_set() and not cancel.wait(.05):
                        pass
                    if cancel.is_set(): break
                    deadline=time.monotonic()
                    meter.reset(float(sim.data.time))
                    emit(status='running')
                before=float(sim.data.time)
                sim.step()
                if paced:
                    deadline+=float(sim.data.time)-before
                    delay=deadline-time.monotonic()
                    if delay>0:time.sleep(min(delay,.020))
                    # A slow camera or control cycle can borrow time from the next
                    # cycles. Cap the backlog after a long workstation stall.
                    elif delay < -1.:deadline=time.monotonic()-.5
                times.append(float(sim.data.time));poses.append(sim.data.qpos.copy());controls.append(sim.data.ctrl.copy());phases.append(sim.phase)
                units.append(sim.part_name if batch else 'part');ordinals.append(sim.order_index if batch else 0)
                srcs.append(sim.orders[sim.order_index]['source'] if batch else order['source'])
                dsts.append(sim.orders[sim.order_index]['target'] if batch else order['target'])
                now=time.monotonic()
                last=float(sim.data.time)
                transition=prev!=sim.phase or sim.status!='running'
                capture_events()
                checkpoint()
                if now-pose_stamp>=1/40 or transition:
                    pose_stamp=now
                    write_json(archive/'pose.json',{'time':last,'qpos':sim.data.qpos.tolist(),'unit':sim.part_name,'phase':sim.phase})
                if sim.nav.frame is not None and eye_frame!=sim.nav.frames:
                    eye_frame=sim.nav.frames
                    detected=cv2.cvtColor(sim.nav.frame,cv2.COLOR_RGB2BGR)
                    corners,ids,_=sim.nav.detected
                    if ids is not None:
                        cv2.aruco.drawDetectedMarkers(detected,corners,ids)
                    ok,buf=cv2.imencode('.jpg',detected,[cv2.IMWRITE_JPEG_QUALITY,86])
                    if ok:
                        filename=f'{eye_frame:07}.jpg'
                        payload=buf.tobytes()
                        (eye_dir/filename).write_bytes(payload)
                        eye_index.write(json.dumps({'t':sim.nav.last_camera,'file':filename,'tags':sim.nav.tag_ids,'stock_visible':True})+'\n')
                        last_eye_packet=base64.b64encode(payload).decode()
                if now-telemetry_stamp<.22 and not transition:
                    continue
                telemetry_stamp=now
                prev=sim.phase
                performance=meter.sample(last)
                view,last_eye_packet=last_eye_packet,None
                fix_age=round(last-sim.nav.last_fix,2) if sim.nav.fixes else None
                leg_torque=np.abs(sim.data.ctrl[sim.leg_a])
                sku_contact=sim._contacts()[0]
                forces=getattr(device,'fixture_peaks',{}) if device else {}
                if not device:
                    forces={' / '.join(pair): sample['force_n'] for pair,sample in sim.peak_fixture_force.items()}
                physics_device=device.device.name if device else 'CPU'
                diag={'base_xy_yaw':sim.nav.pose.tolist(),'route':[x.tolist() for x in sim.nav.route],
                      'goal_reached':bool(sim.nav.at_goal),'localization_lost':bool(sim.nav.lost),'fix_age_s':fix_age,
                      'velocity_command':sim.cmd.tolist(),'pad_names':sorted(sku_contact),'closure':float(sim.closure),
                      'hand_goal_m':sim.target_hand.tolist() if sim.target_hand is not None else None,
                      'planner_calls':gait.plans if gait else None,'tracker_calls':gait.tracker.calls if gait else sim.cycles,
                      'physics_steps':device.steps if device else round(last/sim.model.opt.timestep),
                      'active_contacts':int(sim.data.ncon),'max_leg_torque_nm':round(float(max(leg_torque)),2),
                      'rack_peak_n':round(float(max(forces.values(),default=0)),2),
                      'rack_peak_pair':max(forces,key=forces.get) if forces else None,
                      'backend':order['backend'],'gait':order['gait'],'device':physics_device,
                      'sonic_weight':getattr(gait,'weight',1. if gait else 0.),
                      'optical_relocalizations':getattr(sim.nav,'relocalizations',0),
                      'route_recoveries':getattr(sim.nav,'escape_count',0),'route_blocked':getattr(sim.nav,'no_route',False)}
                info=None
                if batch:
                    info={'layout':'compact','rows':3,'cols':5,'index':sim.order_index,'total':len(sim.orders),'completed':len(sim.completed_orders),
                          'active':sim.orders[sim.order_index],'inventory':sim.inventory(),
                          'source_centers':list(sim.nav.source_centers),'target_centers':list(sim.nav.target_centers)}
                emit(status='running',phase=sim.phase,batch=info,diagnostics=diag,eye=view,seconds=round(last,2),footfalls=sim.steps.tolist(),
                     held=bool(sim._contacts()[0]),shelf=bool(sim.target_contact),
                     tag_fixes=sim.nav.fixes,tag_frames=sim.nav.frames,tag_ids=sim.nav.tag_ids,
                     device=device.device.name if device else 'CPU',events=sorted(sim.events+(sim.batch_events if batch else []), key=lambda e:e.get('t',-1.))[-100:],
                     eye_seconds=sim.nav.last_camera,performance=performance,
                     camera_error='Blender stopped' if preview and preview.poll() is not None else None)
        except Exception as exc:
            import traceback
            with (archive/'worker-error.log').open('a') as log:log.write(traceback.format_exc())
            fault=f'{type(exc).__name__}: {exc}'
            capacity_failure=isinstance(exc,SolverCapacityError)
        if fault and len(times)<2:
            emit(status='error',reason=fault)
            return
        interrupted=cancel.is_set() and sim.status=='running'
        if interrupted and len(times)<2:
            emit(status='canceled',reason='Canceled before motion started')
        else:
            result=sim.summary()
            if fault:
                result.update(success=False,status='error',stop_reason='solver_capacity_exceeded' if capacity_failure else 'worker_error',worker_error=fault)
            elif interrupted:
                result.update(success=False,status='canceled',stop_reason='operator_canceled',canceled_during=sim.phase)
                if batch:
                    result['orders_attempted']=min(len(sim.orders),sim.order_index+1)
            result['performance']=meter.sample(float(sim.data.time))
            if batch:
                result['handling_profile']=order.get('profile','baseline')
                result['pillar_clearance_exit']=revised_exit
                result['hatch_nose_cradle']=getattr(sim,'nose_pocket',False)
                for transfer in result['transfers']:
                    transfer['gait']=order['gait']
            result.update(arm_body_contact=batch,manipulation_hand='right',physics_engine='MuJoCo Warp' if device else 'MuJoCo CPU', locomotion=order['gait'], marker_layout='two heights',policy_sha256=hashlib.sha256((HERE/'physics.py').read_bytes()).hexdigest())
            if device:
                result['backend']=device.evidence()
                if hasattr(device.data,'nv_awake'):
                    result['backend']['automatic_sleep']=True
                    result['backend']['final_awake_dofs']=int(device.data.nv_awake.numpy()[0])
                    result['backend']['overflow']=device.data.overflow.numpy().tolist()
                    if any(result['backend']['overflow']):
                        fault=fault or 'MuJoCo Warp solver capacity exceeded.'
                        result.update(success=False,status='error',stop_reason='solver_capacity_exceeded',worker_error=fault)
            if order['gait']=='sonic-aisle':result['sonic_only_updates']=gait.full_sonic_updates
            if gait:
                result.update(gait='GEAR-SONIC in the aisle; Unitree at the racks' if order['gait']=='sonic-aisle' else 'NVIDIA GEAR-SONIC',planner_calls=gait.plans,tracker_updates=gait.tracker.calls)
            buffer=io.BytesIO()
            stock_trace=dict(order_index=ordinals,active_part=units,source_slot=srcs,target_slot=dsts) if batch else {}
            np.savez_compressed(buffer,time=times,qpos=poses,ctrl=controls,phase=phases,**stock_trace)
            staged=archive/'trajectory.partial'
            staged.write_bytes(buffer.getvalue())
            staged.replace(archive/'trajectory.npz')
            result['trajectory_sha256']=hashlib.sha256(buffer.getvalue()).hexdigest()
            summary_stage=archive/'summary.partial'
            summary_stage.write_text(json.dumps(result,indent=2,default=numpy_scalar)+'\n')
            summary_stage.replace(archive/'summary.json')
            end_status='error' if fault else ('canceled' if interrupted else ('placed' if result['success'] else 'failed'))
            emit(status=end_status,reason=fault or (cancel_reason if interrupted else sim.phase),result=result,
                 trace=base64.b64encode(buffer.getvalue()).decode(),
                 scene=base64.b64encode(gzip.compress(sim.xml.encode())).decode())
    finally:
        checkpoint(force=True)
        release_gpu()
        eye_index.close()
        (archive/'live.stop').touch()
        relay_stop.set()
        relay.join(timeout=1)
        if preview:
            try:preview.wait(timeout=4)
            except subprocess.TimeoutExpired:preview.terminate();preview.wait(timeout=10)
        if getattr(sim,'lens',None):sim.lens.close()
        if sim.nav: sim.nav.close()


if __name__=='__main__':
    if sys.argv[1:]==['--worker']:
        worker()
