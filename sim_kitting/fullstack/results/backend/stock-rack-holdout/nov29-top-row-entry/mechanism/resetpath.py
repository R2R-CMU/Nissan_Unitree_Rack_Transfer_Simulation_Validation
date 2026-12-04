"""Offline pre-check for stock-armreset-gb: take the robot's real configuration 1.7 s into return_to_aisle in the
registered fi orders, move the waist and right arm to the start posture through joint space at the cohort's rate
limits, and report the smallest distance between the right arm/hand and the rest of the robot along the way."""
import json,sys
import numpy as np, mujoco
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
J=['waist_yaw_joint','waist_roll_joint','waist_pitch_joint','right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint','right_wrist_roll_joint','right_wrist_pitch_joint','right_wrist_yaw_joint']
STEP=np.r_[np.full(3,.015),np.full(7,.03)]
runs=[]
for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
    p=json.load(open(Hd+st+'/protocol.json'))
    for c in p['cases']: runs.append(R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment")
m=None; out=[]
for f in runs:
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    if m is None:
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); adr=[int(m.jnt_qposadr[m.joint(x).id]) for x in J]
        sub=lambda b: m.body(b).name
        def chain(b):
            names=[]
            while b>0: names.append(m.body(b).name); b=m.body_parentid[b]
            return names
        armg=[g for g in range(m.ngeom) if m.geom_contype[g]|m.geom_conaffinity[g] and any(n.startswith('right_') and ('shoulder' in n or 'elbow' in n or 'wrist' in n or 'hand' in n) for n in chain(m.geom_bodyid[g])[:1]) or (m.geom_contype[g]|m.geom_conaffinity[g] and any('right_hand' in n or 'right_wrist' in n or 'right_elbow' in n for n in chain(m.geom_bodyid[g])))]
        armb=set(m.geom_bodyid[g] for g in armg)
        robot_root=m.body('pelvis').id
        def isrobot(b):
            while b>0:
                if b==robot_root: return True
                b=m.body_parentid[b]
            return False
        rest=[g for g in range(m.ngeom) if (m.geom_contype[g]|m.geom_conaffinity[g]) and isrobot(m.geom_bodyid[g]) and m.geom_bodyid[g] not in armb and 'right_shoulder' not in m.body(m.geom_bodyid[g]).name]
        start=q[0][adr].copy(); print('arm geoms',len(armg),'other robot geoms',len(rest),'start posture (deg)',np.round(np.degrees(start)).tolist())
    for n in sorted(set(oi)):
        idx=np.where((oi==n)&(ph=='return_to_aisle'))[0]
        if len(idx)<90: continue
        i=idx[np.searchsorted(t[idx]-t[idx[0]],1.7)] if (t[idx[-1]]-t[idx[0]])>1.7 else idx[-1]
        d.qpos[:]=q[i]; cur=q[i][adr].copy(); goal=np.r_[np.zeros(3),start[3:]]; low=9.; pair=None; steps=0; first=None
        while True:
            d.qpos[adr]=cur; mujoco.mj_kinematics(m,d); mujoco.mj_collision(m,d)
            for k in d.contact[:d.ncon]:
                ba,bb=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]
                if (ba in armb)!=(bb in armb) and isrobot(ba) and isrobot(bb):
                    if k.dist<low: low=k.dist; pair=(m.body(ba).name,m.body(bb).name)
            if first is None: first=low
            moved=goal-cur
            if np.abs(moved).max()<.02 or steps>400: break
            cur=cur+moved/max(1.,np.max(np.abs(moved)/STEP)); steps+=1
        out.append((min(low,.05),steps*.02,pair,f[-40:-25],int(n),min(first,.05)))
low=np.array([o[0] for o in out]); dur=np.array([o[1] for o in out])
print('cases',len(out),'| deepest arm-to-body contact the simulator would generate along the path (50 = none): median %.0f mm, 5th percentile %.0f mm, minimum %.0f mm | below 10 mm: %d, touching (<=0): %d'%(np.median(low)*1000,np.percentile(low,5)*1000,low.min()*1000,(low<.010).sum(),(low<=0).sum()))
print('duration of the move: median %.1f s, 90th percentile %.1f s, longest %.1f s'%(np.median(dur),np.percentile(dur,90),dur.max()))
print('already in contact at the starting configuration (recorded state):',sum(o[5]<=0 for o in out))
for o in sorted(out,key=lambda o:o[0])[:8]: print('  %.1f mm  %.1f s  %s  %s part %d (at start %.1f mm)'%(o[0]*1000,o[1],o[2],o[3],o[4],o[5]*1000))
