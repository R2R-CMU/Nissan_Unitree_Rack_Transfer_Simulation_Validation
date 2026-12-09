"""Collider volume outside the scanned visual, and visual not covered (Monte Carlo, batched to bound memory)."""
import sys,os,json,numpy as np,trimesh
from scipy.spatial import ConvexHull
f=sys.argv[1]; v=trimesh.load(f+'/visual.stl')
if v.volume<0: v.invert()
H=[trimesh.load(f'{f}/{n}') for n in sorted(os.listdir(f)) if n.startswith('p') and n.endswith('.obj')]
rng=np.random.default_rng(0); lo,hi=v.bounds; N=60000; P=rng.uniform(lo,hi,(N,3)); box=np.prod(hi-lo)
inc=np.zeros(N,bool)
for h in H:
    hl,hh=h.bounds; s=np.where(np.all((P>=hl)&(P<=hh),axis=1))[0]
    if len(s): E=ConvexHull(h.vertices).equations; inc[s[np.all(P[s]@E[:,:3].T+E[:,3]<=1e-9,axis=1)]]=True
inv=np.zeros(N,bool)
for i in range(0,N,3000): inv[i:i+3000]=v.contains(P[i:i+3000])
r=dict(pieces=len(H),visual_cm3=round(v.volume*1e6,1),collider_outside_visual_cm3=round(box*(inc&~inv).mean()*1e6,1),visual_not_covered_cm3=round(box*(inv&~inc).mean()*1e6,1),extents_m=np.round(v.extents,4).tolist())
json.dump(r,open(f+'/report.json','w'),indent=1); print(r)
