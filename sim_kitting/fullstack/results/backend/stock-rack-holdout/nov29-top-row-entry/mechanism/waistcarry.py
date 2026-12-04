import json,numpy as np,mujoco,collections
Hd='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
p=json.load(open(Hd+'dec03-orders-arm-posture/protocol.json'))
for arm,c in p['arms'].items():
    rows=[]
    for k in p['cases']:
        f=R+f"{c}-{k['seed']}-head-wrist-rgbd-shipment"; sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); wy=int(m.jnt_qposadr[m.joint('waist_yaw_joint').id])
        for n,o in enumerate(sc['by_order']):
            idx=np.where((oi==n)&(ph=='carry'))[0]
            if not o['attempted'] or not len(idx): continue
            i0=np.where((oi==n)&(ph=='lift'))[0]
            rows.append(dict(fam=o['family'][:4],w=np.degrees(q[idx[-1]][wy]),w0=np.degrees(q[idx[0]][wy]),wl=np.degrees(q[i0[0]][wy]) if len(i0) else np.nan,un=bool(o['accepted'] and not o['robot_requested_help']),drop=bool(o['drop']),stop=o['stop'],first=n==0))
    print('==',arm,c,'parts with a carry',len(rows))
    for fam in ('lh_u','uppe','back'):
        r=[x for x in rows if x['fam']==fam]; w=np.array([x['w'] for x in r])
        big=[x for x in r if abs(x['w'])>=25]; small=[x for x in r if abs(x['w'])<25]
        print('  %s end-of-carry waist yaw median %5.1f [%5.1f..%5.1f]; at start of lift %5.1f; start of carry %5.1f | >=25 deg: n=%d unaided %d drops %d (%s) | <25: n=%d unaided %d drops %d'%(fam,np.median(w),*np.percentile(w,[10,90]),np.nanmedian([x['wl'] for x in r]),np.median([x['w0'] for x in r]),len(big),sum(x['un'] for x in big),sum(x['drop'] for x in big),dict(collections.Counter(x['stop'][:22] for x in big if not x['un']).most_common(2)),len(small),sum(x['un'] for x in small),sum(x['drop'] for x in small)))
