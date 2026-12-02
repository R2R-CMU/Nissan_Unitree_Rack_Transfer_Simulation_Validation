import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
yawq=lambda qq: np.arctan2(2*(qq[0]*qq[3]+qq[1]*qq[2]),1-2*(qq[2]**2+qq[3]**2))
import sys
for co in sys.argv[1:]:
    for f in glob.glob(R+f'stock-{co}-*'):
        if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
        ctx='order' if f.endswith('shipment') else 'single'
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        mujoco.mj_forward(m,d); rack=yawq(d.xquat[m.body('source_cart').id])
        for n,o in enumerate(sc['by_order']):
            if not o['attempted']: continue
            idx=np.where(oi==n)[0]; li=idx[ph[idx]=='lift']; ex=idx[ph[idx]=='extract']
            if not len(li): continue
            i=li[-1]; b=m.body('part_%02d'%o['source']).id
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d)
            if np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.08: continue
            lost=False
            if len(ex):
                d.qpos[:]=q[ex[-1]]; mujoco.mj_kinematics(m,d); lost=np.linalg.norm(d.xpos[b]-d.site_xpos[s])>.12
            rel=np.degrees((yawq(q[i,3:7])-rack+np.pi)%(2*np.pi)-np.pi)
            # pelvis position in the rack frame (along the rack) relative to the part
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); dv=d.xpos[b][:2]-q[i,:2]; c,sn=np.cos(-rack),np.sin(-rack); along=(sn*dv[0]+c*dv[1])*1000
            rows.append(dict(pos=n+1,src=o['source'],ctx=ctx,fam=o['family'][:9],yaw=rel,along=along,lost=bool(lost),seated=bool(o['accepted'])))
import collections
q3=lambda a:'%6.1f (%6.1f to %6.1f)'%(np.median(a),*np.percentile(a,[25,75]))
for ctx in ('single','order'):
    by=collections.defaultdict(list)
    for x in rows:
        if x['ctx']==ctx: by[(x['pos'] if ctx=='order' else 0,x['src'],x['fam'])].append(x['along'])
    for k in sorted(by):
        if len(by[k])>=3: print('%-6s position %2d  S%02d %-9s n=%3d | part along the rack from the pelvis at lift %s mm'%(ctx,k[0],k[1],k[2],len(by[k]),q3(by[k])))
