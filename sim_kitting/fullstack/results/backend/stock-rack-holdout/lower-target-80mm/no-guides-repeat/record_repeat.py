"""Record a new physical continuation of the unmodified receiver checkpoint experiment."""
from dataclasses import replace
from hashlib import sha256
import importlib.util
import json
from pathlib import Path

import cv2
import imageio_ffmpeg
import numpy as np

from sim_kitting.fullstack.onboard_capture import SensorRecorder
from sim_kitting.fullstack.onboard_trials import HERE

ROOT=Path(__file__).resolve().parent
SOURCE=ROOT.parent/'receiver_checkpoint.py'
assert sha256(SOURCE.read_bytes()).hexdigest()=='ff8b86e923a4b2ad911566d4a8b85c5ae4aba9065112036b25957f1111e059a4'
spec=importlib.util.spec_from_file_location('receiver_checkpoint',SOURCE)
original=importlib.util.module_from_spec(spec);spec.loader.exec_module(original)
plant=original.factory_engine
folder=ROOT/'physical-record'
archive=HERE/'results/onboard/stock-pilot-am-64420181-head-rgbd-s03'
if folder.exists() or (ROOT/'repeat-score.json').exists():raise RuntimeError('Repeat already recorded or partial; preserve it.')
folder.mkdir()
rows=[];controls=[]
def capture(job):
    """Attach passive observers after the original code reconstructs the held state."""
    eng=plant(job)
    start=float(job.data.time);policy=job.policy
    sensors=SensorRecorder(folder/'sensors');sensors.tap(job.imager)
    (folder/'scene.xml').write_text(job.xml)
    original_tick=job.control_tick;original_close=job.close;original_update=policy.update
    def record_state():
        d=job.data
        rows.append((float(d.time)-start,float(d.time),d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),policy.phase,job.targetq.copy(),job.kp.copy(),job.kd.copy()))
    record_state()
    def record_packet(sample, frames):
        targets=original_update(sample,frames)
        controls.append((float(sample.time),sample.position.copy(),sample.velocity.copy(),sample.gyro.copy(),sample.acceleration.copy(),targets.copy(),policy.kp.copy(),policy.kd.copy(),policy.phase))
        return targets
    policy.update=record_packet
    def tick():
        original_tick();record_state()
    job.control_tick=tick
    def close():
        sensors.close()
        columns=('time','sim_time','qpos','qvel','ctrl','phase','command','kp','kd')
        state={k:np.array([r[i] for r in rows]) for i,k in enumerate(columns)}
        n=len(rows)
        state.update(active_part=np.repeat('part_03',n),source_slot=np.repeat(2,n),target_slot=np.repeat(2,n),order_index=np.repeat(0,n))
        np.savez_compressed(folder/'trajectory.npz',**state)
        cols=('sim_time','position','velocity','gyro','acceleration','command','kp','kd','phase')
        np.savez_compressed(folder/'observed-bus.npz',**{k:np.array([r[i] for r in controls]) for i,k in enumerate(cols)})
        (folder/'summary.json').write_text(json.dumps(dict(t=rows[-1][0],branch_sim_start=start,absolute_sim_end=rows[-1][1],
            final_phase=policy.phase,completed=int(policy.status=='complete'),orders_requested=1,
            orders=job.orders,backend='MuJoCo Warp',controller={'gait':'sonic-aisle'},
            scope='Restored D03 diagnostic: recording begins with the hatch already in the right hand; two receiving guides removed.'),indent=2))
        original_close()
    job.close=close
    return eng
original.factory_engine=capture
original.test(archive,'no-guides',json.loads((ROOT.parent/'original-survey.json').read_text()),ROOT/'repeat-score.json')

# Retain absolute original exposure timestamps. Use the last incoming recorded exposure
# until the first new frame actually delivered during this independent continuation.
summary=json.loads((folder/'summary.json').read_text());start=summary['branch_sim_start'];duration=summary['t']
raw=json.loads((folder/'sensors/exposures.json').read_text())
prefix=json.loads((archive/'sensors/exposures.json').read_text())
first=max((r for r in prefix if r['camera']=='head' and r['t']<=start),key=lambda r:r['t'])
exps=[(first,archive/'sensors')]+[(r,folder/'sensors') for r in raw if r['camera']=='head']
t=np.array([r['t']-start for r,_ in exps]);assert all(np.diff(t)>0) and t[0]<=0
fps=25;n=max(2,round(duration*fps));targets=np.arange(n)/fps;targets[-1]=duration
ix=np.searchsorted(t,targets,side='right')-1
assert ix.min()>=0
path=folder/'policy-head.mp4';writer=None;current=-1
try:
    for j in ix:
        if j!=current:
            meta,where=exps[j];rgb=cv2.cvtColor(cv2.imread(str(where/meta['rgb'])),cv2.COLOR_BGR2RGB)
            assert sha256(rgb.tobytes()).hexdigest()==meta['rgb_sha256']
            current=j
        if writer is None:
            h,w=rgb.shape[:2];writer=imageio_ffmpeg.write_frames(str(path),(w,h),fps=fps,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',macro_block_size=1,quality=None,output_params=['-threads','1','-crf','16','-movflags','+faststart']);writer.send(None)
        writer.send(rgb)
finally:
    if writer:writer.close()
(folder/'policy-head.json').write_text(json.dumps(dict(fps=fps,frames=n,encoded_s=n/fps,original_sim_start=start,absolute_original_first_frame=first['t'],new_exposures=len(raw),sha256=sha256(path.read_bytes()).hexdigest(),trajectory_sha256=sha256((folder/'trajectory.npz').read_bytes()).hexdigest()),indent=2))
