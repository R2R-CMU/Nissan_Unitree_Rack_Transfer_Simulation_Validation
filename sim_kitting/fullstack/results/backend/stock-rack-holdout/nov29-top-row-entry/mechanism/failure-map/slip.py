"""For parts the robot abandoned with stop load_observation_missing/camera_timeout: did the part move in the hand before the abandon?"""
import json,sys,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[r for r in json.load(open('all.json')) if r['attempted'] and r['lost_phase']=='abandon_part']
cache={}
for r in rows:
    f=R+r['run']
    if f not in cache:
        t=np.load(f+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(f+'/scene.xml')
        cache={f:(t,m,np.array([str(v) for v in t['phase']]))}
    t,m,ph=cache[f]; d=mujoco.MjData(m); q=t['qpos']; oi=t['order_index']
    a=[int(m.jnt_qposadr[j]) for j in range(m.njnt) if m.jnt_type[j]==0 and m.body(m.jnt_bodyid[j]).name==r['part']][0]
    hb=m.body('right_wrist_yaw_link').id
    idx=np.where(oi==r['n'])[0]; P=ph[idx]
    def rel(i):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
        return d.xmat[hb].reshape(3,3).T@(q[i,a:a+3]-d.xpos[hb])
    try:
        i0=idx[np.where(P=='lift')[0][-1]]
    except IndexError: i0=None
    ab=np.where(P=='abandon_part')[0]; i1=idx[ab[0]-1] if len(ab) else None
    before=[p for p in dict.fromkeys(P[:ab[0]])][-3:] if len(ab) else []
    if i0 is None or i1 is None: print(r['stop'],r['family'][:8],'no lift/abandon'); continue
    dr=np.linalg.norm(rel(i1)-rel(i0))*1000
    print('%-40s %-10s S%02d->D%02d  part moved in hand %.0f mm between lift and abandon; phases before abandon %s'%(r['stop'],r['family'][:9],r['source'],r['destination'],dr,before))
