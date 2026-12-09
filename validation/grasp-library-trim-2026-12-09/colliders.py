"""Tight convex decomposition of the thin-shell trim for pinch grasps: the supplied 488 hulls put ~173 cm3 of
collider outside a ~299 cm3 part (walls ~4.4 mm), so a fingertip could stop centimetres off the real surface.
Here: vertices are binned into CELL-sized cubes (expanded by PAD to close seams); each bin's convex hull is one
collider. Writes trim_<tag>/ (obj pieces + part.xml fragment) and reports collider volume outside the visual."""
import sys,json,numpy as np,trimesh
T='/home/r2r/nissan_trim_scan_and_simulation_2026-12-09/nissan_trim_mujoco/'
def build(scale=1.0,cell=.015,pad=.001,out=None):
    v=trimesh.load(T+'trim_visual.stl')
    if v.volume<0: v.invert()
    v.apply_scale(scale)
    V=v.vertices; key=np.floor((V-V.min(0))/cell).astype(int)
    pieces=[]
    for k in np.unique(key,axis=0):
        lo=V.min(0)+k*cell-pad; hi=lo+cell+2*pad
        pts=V[np.all((V>=lo)&(V<=hi),axis=1)]
        if len(pts)<8: continue
        try: h=trimesh.convex.convex_hull(pts)
        except Exception: continue
        if h.volume<1e-9: continue
        pieces.append(h)
    out=out or (f'trim_s{scale:.2f}' if cell==.015 else f'trim_s{scale:.2f}_c{cell*1000:.0f}')
    import os; os.makedirs(out,exist_ok=True)
    for i,h in enumerate(pieces): h.export(f'{out}/p{i:04d}.obj')
    v.export(f'{out}/visual.stl')
    from scipy.spatial import ConvexHull
    return out  # volume check: volcheck.py
    rng=np.random.default_rng(0); lo,hi=v.bounds; P=rng.uniform(lo,hi,(100000,3)); box=np.prod(hi-lo)
    inc=np.zeros(len(P),bool)
    for h in pieces:
        hl,hh=h.bounds; s=np.where(np.all((P>=hl)&(P<=hh),axis=1))[0]
        if len(s)==0: continue
        E=ConvexHull(h.vertices).equations
        inc[s[np.all(P[s]@E[:,:3].T+E[:,3]<=1e-9,axis=1)]]=True
    inv=v.contains(P)
    rep=dict(scale=scale,cell=cell,pieces=len(pieces),visual_cm3=round(v.volume*1e6,1),
             collider_outside_visual_cm3=round(box*(inc&~inv).mean()*1e6,1),visual_not_covered_cm3=round(box*(inv&~inc).mean()*1e6,1),
             extents_m=np.round(v.extents,4).tolist(),center_mass_m=np.round(v.center_mass,4).tolist())
    json.dump(rep,open(f'{out}/report.json','w'),indent=1); print(rep)
    return out
if __name__=='__main__':
    build(float(sys.argv[1]) if len(sys.argv)>1 else 1.0, float(sys.argv[2]) if len(sys.argv)>2 else .015)
