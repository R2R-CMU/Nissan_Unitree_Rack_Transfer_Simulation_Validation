"""Join offline physical labels after measuring effort and visibility in archived sensor data."""
import json
from pathlib import Path
import mujoco
import numpy as np
R=Path(__file__).resolve().parent
root=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
get=lambda p:json.loads(p.read_text())
def episodes(times,active,gap=.035):
    where=np.flatnonzero(active)
    if not len(where):return []
    groups=np.split(where,np.flatnonzero(np.diff(times[where])>gap)+1)
    return [[round(float(times[g[0]]),3),round(float(times[g[-1]]),3)] for g in groups]
def physical(folder,source,dest,t_low,t_high):
    m=mujoco.MjModel.from_xml_path(str(folder/'scene.xml'));d=mujoco.MjData(m)
    unit=m.body(f'part_{source:02d}').id
    robot=np.array([m.body(int(i)).name.startswith('right_hand') for i in m.geom_bodyid])
    target=np.array([(m.geom(i).name or '').startswith(f'target_cell{dest:02d}_') for i in range(m.ngeom)])
    floor=m.geom('floor').id
    contact=[]
    with np.load(folder/'trajectory.npz') as f:
        t=f['time'].copy();positions=f['qpos']
        idx=np.flatnonzero((t>=t_low)&(t<=t_high))
        for i in idx:
            d.qpos[:]=positions[i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            c=d.contact.geom[:d.ncon][d.contact.dist[:d.ncon]<=.0005]
            body=m.geom_bodyid[c]; other=np.r_[c[body[:,0]==unit,1],c[body[:,1]==unit,0]]
            contact.append((bool(robot[other].any()),bool(target[other].any()),bool((other==floor).any())))
    a=np.array(contact);return {k:episodes(t[idx],a[:,j]) for j,k in enumerate(('right_hand','destination_fixture','floor'))} if len(a) else {}
def metric(x):return [round(float(q),3) for q in np.percentile(x,[10,50,90])]
def inspect(path):
    doc=get(path);folder=root/doc['run']; s=get(folder/'onboard-score.json');o=s['by_order'][0]
    raw=doc['measurements'];phases={}
    for phase in sorted({x['phase'] for x in raw}):
        h=[x for x in raw if x['phase']==phase]; detected=[x for x in h if x['ids']];vis=[x for x in h if x['inside']]
        phases[phase]=dict(start=h[0]['t'],end=h[-1]['t'],frames=len(h),with_serial=len(detected),pinch_in_frame=len(vis),
            target_serial_times=[x['t'] for x in detected],pinch_uv_at_start=h[0]['grip_uv'])
    with np.load(folder/'robot-bus.npz') as f:
        b={k:f[k] for k in ('time','position','command','kp','kd','velocity','phase')}
    t=b['time'];ph=b['phase'];old=np.maximum(np.arange(len(t))-1,0)
    demand=b['kp'][old]*(b['command'][old]-b['position'])-b['kd'][old]*b['velocity']
    m=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'));fingers=[i for i in range(m.nu) if m.actuator(i).name.startswith('right_hand')]
    thumb=[i for i in fingers if 'thumb' in m.actuator(i).name];opp=[i for i in fingers if i not in thumb]
    th=np.linalg.norm(demand[:,thumb],axis=1);fi=np.linalg.norm(demand[:,opp],axis=1)
    light=(th<.12)&(fi<.20);runs={}
    for k in ('insert','lower','open','withdraw','preinsert','orient_payload','carry','inspect_load'):
        v=episodes(t,light & (ph==k));runs[k]=[q for q in v if q[1]-q[0]>=.25]
    events=get(R.parent/'nov29-all-cell-tag-comparison/physics-checks.json')[f'D{o["destination"]:02d}']
    arm=events['reduced' if doc['run'].startswith('stock-tags94') else 'baseline']
    assert arm['run']==doc['run']
    event=arm['evidence_of_drop']; ref=event['time_s'] if event else next((v['t'] for v in raw if v['phase']=='open'),None)
    pos=phases.get('insert',{});t0=pos.get('start',0)
    if t0:
        lo=t0-1;hi=max(min(t[-1],t0+13),ref+2 if ref else 0)
        if doc['run'].endswith('s10') and doc['run'].startswith('stock-tags94'):hi=34
        geometry=physical(folder,o['source'],o['destination'],lo,hi)
    else:lo=hi=None;geometry={}
    windows={}
    if ref:
        for name,start,end in [('before',ref-.8,ref-.16),('after',ref+.08,ref+.80)]:
            mask=(t>=start)&(t<end)
            if mask.any():windows[name]=dict(window_s=[round(float(start),3),round(float(end),3)],thumb_pd_norm=metric(th[mask]),opposing_pd_norm=metric(fi[mask]))
    return dict(run=doc['run'],scored_event=event,source=o['source'],dest=o['destination'],stop=o['stop'],
        bus_sha256=doc['bus_sha256'],calibration_sha256=doc['calibration_sha256'],exposure_manifest_sha256=doc['exposure_manifest_sha256'],
        trajectory_sha256=arm['trajectory_sha256'],phases=phases,physical_contact_window=[lo,hi],physical_contacts=geometry,
        two_digit_groups_low_250ms=runs,effort_windows=windows)
if __name__=='__main__':
    rows={p.name.split('-observations.json')[0]:inspect(p) for p in sorted(R.glob('*-observations.json'))}
    print('Audited',len(rows));(R/'metrics.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
