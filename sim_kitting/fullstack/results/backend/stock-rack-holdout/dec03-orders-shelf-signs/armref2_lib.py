"""Scorer-side diagnosis (corrected indexing: sources are 1-based in both pilots and order scores).
Arm joint configuration and stance at hand-close in ORDERS against SINGLE transfers from the same source pocket;
dose-response within later parts only."""
import json,os,collections
import numpy as np, mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
J=['right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint','right_wrist_roll_joint','right_wrist_pitch_joint','right_wrist_yaw_joint']
W=['waist_yaw_joint','waist_roll_joint','waist_pitch_joint']
M={}
def model(f):
    if 'm' not in M:
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); M['m']=m; M['adr']=[int(m.jnt_qposadr[m.joint(x).id]) for x in J]; M['w']=[int(m.jnt_qposadr[m.joint(x).id]) for x in W]
        M['root']=[int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0 and m.joint(j).name.startswith(('floating','pelvis','root'))]
        if not M['root']: M['root']=[0]
        M['d']=mujoco.MjData(m)
    return M['m']
def sample(f,q,i,src):
    m=model(f); d=M['d']; d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
    pel=m.body('pelvis').id; Rp=d.xmat[pel].reshape(3,3); part=d.xpos[m.body('part_%02d'%src).id]; hand=d.xpos[m.body('right_wrist_yaw_link').id]
    rel=Rp.T@(part-d.xpos[pel]); pitch=np.degrees(np.arcsin(-Rp[2,0])); roll=np.degrees(np.arctan2(Rp[2,1],Rp[2,2]))
    return dict(arm=np.degrees(q[i][M['adr']]),waist=np.degrees(q[i][M['w']]),side=rel[1]*1000,fwd=rel[0]*1000,pitch=pitch,roll=roll)
def load(f):
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); return tr['qpos'],np.array([str(v) for v in tr['phase']]),tr['order_index']
ref=collections.defaultdict(list)
for l in open(Hd+'nov29-top-row-entry/pilots.jsonl'):
    r=json.loads(l)
    if not any(k in r['run'] for k in ('opentop-fi','settle-fk','guarded-fl','tightdock-fn','stallguard-fm')): continue
    f=R+r['run']
    if not os.path.exists(f+'/trajectory.npz'): continue
    q,ph,oi=load(f); idx=np.where(ph=='close')[0]
    if len(idx):
        try: ref[r['source']].append(sample(f,q,idx[0],r['source']))
        except KeyError: ref[r['source']].append(sample(f,q,idx[0],r['source']-1))
M.clear()
print('singles per source pocket (1-based):',{k:len(v) for k,v in sorted(ref.items())})
for k in []:
    A=np.array([s['arm'] for s in ref[k]]); print('  S%02d singles at close: arm '%k+' '.join('%4.0f'%v for v in np.median(A,0))+' | part sideways from pelvis %4.0f mm (+-%2.0f), forward %4.0f | pelvis pitch %5.2f'%(np.median([s['side'] for s in ref[k]]),np.std([s['side'] for s in ref[k]]),np.median([s['fwd'] for s in ref[k]]),np.median([s['pitch'] for s in ref[k]])))

def order_rows(f):
    sc=json.load(open(f+'/onboard-score.json')); q,ph,oi=load(f); rows=[]
    for n,o in enumerate(sc['by_order']):
        s=o['source']
        if not o['attempted'] or len(ref.get(s,[]))<2: continue
        idx=np.where((oi==n)&(ph=='close'))[0]
        if not len(idx): continue
        M.clear(); a=sample(f,q,idx[0],s); med=np.median(np.array([x['arm'] for x in ref[s]]),0)
        rows.append(dict(n=n,src=s,fam=o['family'][:4],dev=float(np.abs(a['arm']-med).max()),dside=a['side']-np.median([x['side'] for x in ref[s]]),pitch=a['pitch'],
            seated=bool(o['accepted']),unaided=bool(o['accepted'] and not o['robot_requested_help'] and not o['operator_intervention']),drop=bool(o['drop'])))
    return rows
