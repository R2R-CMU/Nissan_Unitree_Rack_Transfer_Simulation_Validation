import json,glob,os
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
for co in ('opentop-fi','lookwait-fq','nowindup-fr'):
    v=[]; peak=[]
    for f in glob.glob(R+f'stock-{co}-*-shipment'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(x) for x in tr['phase']]); oi=tr['order_index']; ctrl=tr['ctrl']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        wq=[m.joint(n).qposadr[0] for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            idx=np.where(oi==n)[0]; ca=idx[ph[idx]=='carry']; nx=idx[np.isin(ph[idx],('orient_payload','preinsert'))]
            if not len(ca): continue
            i=ca[-1]; b=m.body('part_%02d'%o['source']).id; d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); held=np.linalg.norm(d.xpos[b]-d.site_xpos[s])<.08
            w=np.abs(np.degrees(q[i][wq])).max(); miss=o['stop'].replace('camera_timeout_','').startswith('load_observation_missing')
            # largest waist angle reached within 2 s after the carry ends (the swing on release), if the order went on
            after=np.abs(np.degrees(q[i:i+100][:,wq])).max() if i+100<len(q) else np.nan
            v.append((w,held,miss,after))
    a=np.array([(x[0],x[3]) for x in v]); held=np.array([x[1] for x in v]); miss=np.array([x[2] for x in v])
    print('%-12s arrivals n=%3d | waist at end of carry: median %.1f deg, at or above 25 deg in %d (%.0f%%) | largest waist angle in the following 2 s: median %.1f, at or above 30 deg in %d (%.0f%%) | held part "not seen": %d of %d held arrivals'%(co,len(v),np.median(a[:,0]),(a[:,0]>=25).sum(),100*(a[:,0]>=25).mean(),np.nanmedian(a[:,1]),(a[:,1]>=30).sum(),100*np.nanmean(a[:,1]>=30),(miss&held).sum(),held.sum()))
