import json,glob,sys,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
J=['right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint','right_wrist_roll_joint','right_wrist_pitch_joint','right_wrist_yaw_joint']
for pat in sys.argv[1:]:
    out={k:[] for k in ('first walk end','later: aisle end','later: walk start+1s','later: walk mid','later: walk end','first reach_pre end','later: reach_pre end','first close','later: close')}
    for f in sorted(glob.glob(R+pat))[:6]:
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); adr=[int(m.jnt_qposadr[m.joint(x).id]) for x in J]; s0=q[0][adr]
        dev=lambda i: np.degrees(np.abs(q[i][adr]-s0).max())
        for n in sorted(set(oi)):
            w=np.where((oi==n)&(ph=='walk_to_source'))[0]; rp=np.where((oi==n)&(ph=='reach_pre'))[0]; c=np.where((oi==n)&(ph=='close'))[0]; a=np.where((oi==n-1)&(ph=='return_to_aisle'))[0]
            if len(w)<60: continue
            if n==0:
                out['first walk end'].append(dev(w[-1]))
                if len(rp): out['first reach_pre end'].append(dev(rp[-1]))
                if len(c): out['first close'].append(dev(c[0]))
            else:
                if len(a): out['later: aisle end'].append(dev(a[-1]))
                out['later: walk start+1s'].append(dev(w[min(50,len(w)-1)])); out['later: walk mid'].append(dev(w[len(w)//2])); out['later: walk end'].append(dev(w[-1]))
                if len(rp): out['later: reach_pre end'].append(dev(rp[-1]))
                if len(c): out['later: close'].append(dev(c[0]))
    print(pat,'| largest arm joint difference from the start posture (deg): median [25th..75th]')
    for k,v in out.items():
        if v: print('   %-22s n=%3d  %4.0f [%4.0f..%4.0f]'%(k,len(v),np.median(v),*np.percentile(v,[25,75])))
