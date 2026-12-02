"""Scorer-side: at the moment the hand starts to open, split the part's error into (1) where the true hand (tool
site) is relative to where it is for seated placements in the same pocket, along the insertion axis / sideways /
up, and (3) how far the part has shifted in the hand since the end of lift. Ground truth, diagnosis only."""
import json,sys
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
H='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/'
SITE=sys.argv[1]; rows=[]
for st in sys.argv[2:]:
    p=json.load(open(H+st+'/protocol.json'))
    for arm,co in p['arms'].items():
        for k in p['cases']:
            f=R+f"{co}-{k['seed']}-head-wrist-rgbd-shipment"
            try: sc=json.load(open(f+'/onboard-score.json'))
            except Exception: continue
            tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site(SITE).id
            for n,o in enumerate(sc['by_order']):
                if not o['attempted'] or not o['physically_released']: continue
                kind='seated' if o['accepted'] else 'dropped' if o['drop'] else 'crooked' if o['in_assigned_pocket'] else None
                idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']; li=idx[ph[idx]=='lift']; ins=idx[ph[idx]=='insert']
                if kind is None or not len(w) or not len(li) or not len(ins): continue
                b=m.body('part_%02d'%o['source']).id
                def pose(i):
                    d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); return d.site_xpos[s].copy(),d.site_xmat[s].reshape(3,3).copy(),d.xpos[b].copy()
                h0,F0,p0=pose(li[-1]); h1,F1,p1=pose(w[0]); hi,_,_=pose(ins[0])
                ax=h1-hi; ax[2]=0; ax/=max(np.linalg.norm(ax),1e-9)   # insertion direction actually travelled
                shift=F1.T@(p1-h1)-F0.T@(p0-h0)
                rows.append(dict(fam=o['family'][:9],kind=kind,dest=o['destination'],h=h1,ax=ax,shift=np.linalg.norm(shift)*1000))
ref={}
for dst in set(r['dest'] for r in rows):
    s_=[r for r in rows if r['dest']==dst and r['kind']=='seated']
    if len(s_)>=2: ref[dst]=(np.median([r['h'] for r in s_],axis=0),np.median([r['ax'] for r in s_],axis=0))
q3=lambda a:'%4.0f (%4.0f to %4.0f)'%(np.median(a),*np.percentile(a,[25,75]))
for fam in ('lh_upper_','upper_hat','back_door'):
    for kind in ('seated','crooked','dropped'):
        r=[x for x in rows if x['fam']==fam and x['kind']==kind and x['dest'] in ref]
        if not r: continue
        al=[];la=[];up=[]
        for x in r:
            c,ax=ref[x['dest']]; ax=ax/np.linalg.norm(ax); e=(x['h']-c)*1000; al.append(e[:2]@ax[:2]); la.append(abs(e[0]*-ax[1]+e[1]*ax[0])); up.append(e[2])
        print('%-9s %-8s n=%3d | true hand vs seated hand: along insertion %s mm, sideways %s, up %s | part shift in hand since lift %s mm'%(fam,kind,len(r),q3(al),q3(la),q3(up),q3([x['shift'] for x in r])))
