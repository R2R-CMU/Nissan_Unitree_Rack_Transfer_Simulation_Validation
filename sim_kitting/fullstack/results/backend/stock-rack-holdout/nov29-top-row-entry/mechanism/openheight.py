import json,glob,os
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
out={}
for co in ('opentop-fi','settle-fk','guarded-fl'):
    for ctx,pat in (('order','*-shipment'),('single','*-s[0-9][0-9]')):
        rows=[]
        for f in glob.glob(R+f'stock-{co}-{pat}'):
            if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
            sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
            m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
            for n,o in enumerate(sc['by_order']):
                if not o['attempted'] or o['family'][:9]!='back_door' or not o['physically_released']: continue
                idx=np.where(oi==n)[0]; w=idx[ph[idx]=='open']
                if not len(w): continue
                b=m.body('part_%02d'%o['source']).id; sh=m.geom('target_cell%02d_shelf'%o['destination']).id
                d.qpos[:]=q[w[0]]; mujoco.mj_forward(m,d); rows.append(((d.xpos[b]-d.geom_xpos[sh])[2]*1000-71.,bool(o['accepted'])))
        if rows:
            h=np.array([r[0] for r in rows]); s=np.array([r[1] for r in rows])
            print('%-11s %-6s released back doors n=%2d seated %2d | part height above its rest height when the hand opens: median %4.1f mm (quartiles %4.1f to %4.1f), over 15 mm: %d'%(co,ctx,len(rows),s.sum(),np.median(h),*np.percentile(h,[25,75]),(h>15).sum()))
