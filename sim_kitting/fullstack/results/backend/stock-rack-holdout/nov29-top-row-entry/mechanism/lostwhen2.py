"""Scorer-side: for every part scored as dropped in the row-per-family lineage orders, the controller phase in
which the part left the hand (first tick its centre is more than 12 cm from the grasp point after having been
within 8 cm), and whether the hand was open by command at that moment. Ground truth, diagnosis only."""
import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
detail=collections.Counter(); c=collections.Counter(); byfam=collections.defaultdict(collections.Counter); n=0; att=0
for co in ('opentop-fi','settle-fk','guarded-fl','stallguard-fm','tightdock-fn','placeanyway-fo','nodrop-fp'):
    for f in glob.glob(R+f'stock-{co}-*-shipment'):
        if not os.path.exists(f+'/onboard-score.json'): continue
        sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
        for k,o in enumerate(sc['by_order']):
            att+=bool(o['attempted'])
            if not o['attempted'] or not o['drop']: continue
            n+=1; idx=np.where(oi==k)[0]; b=m.body('part_%02d'%o['source']).id; was=False; where=None
            for i in idx[::2]:
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); dist=np.linalg.norm(d.xpos[b]-d.site_xpos[s])
                if dist<.08: was=True
                elif was and dist>.12: where=ph[i]; break
            key=where if where else ('never held' if not was else 'still in hand at the end of the order part')
            if key in ('open','withdraw','lower','verify_placement'): key='released at the pocket (open/withdraw)'
            if key in ('abandon_part',):
                w=idx[ph[idx]=='abandon_part'][0]; before=ph[w-1] if w>0 else '?'
                detail[(o['stop'].replace('camera_timeout_','')[:26],before,o['family'][:9])]+=1
                key='hand opened on giving up'
            c[key]+=1; byfam[o['family'][:9]][key]+=1
print('attempted parts',att,'dropped',n)
for k,v in c.most_common(): print('  %3d  %s'%(v,k))
for fam,cc in byfam.items(): print(fam,dict(cc.most_common()))

print('hand opened on giving up, by reason / phase it was in / family:')
for k,v in detail.most_common(): print('  %2d  %s'%(v,k))
