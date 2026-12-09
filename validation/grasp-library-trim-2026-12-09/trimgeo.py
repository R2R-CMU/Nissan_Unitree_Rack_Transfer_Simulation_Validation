import trimesh,numpy as np,json
T='/home/r2r/nissan_trim_scan_and_simulation_2026-12-09/nissan_trim_mujoco/'
v=trimesh.load(T+'trim_visual.stl')
if v.volume<0: v.invert()
print('faces',len(v.faces),'watertight',v.is_watertight,'area cm2 %.0f'%(v.area*1e4),'volume cm3 %.0f'%(v.volume*1e6),'extents',np.round(v.extents,3))
rng=np.random.default_rng(0); p,fi=trimesh.sample.sample_surface(v,4000,seed=0); n=v.face_normals[fi]
loc,ri,_=v.ray.intersects_location(p-n*1e-4,-n,multiple_hits=False)
th=np.full(len(p),np.nan); th[ri]=np.linalg.norm(loc-p[ri],axis=1)
print('wall thickness mm percentiles 10/25/50/75/90:',np.round(np.nanpercentile(th,[10,25,50,75,90])*1000,1),'no-hit',np.isnan(th).mean().round(3))
print('fraction <= 20 mm (pinchable between pads if pads can close that far): %.2f'%np.nanmean(th<=.02))
print('mass at 1.0 g/cm3 (PP~0.9, ABS~1.05): %.0f g; at scale .87: %.0f g'%(v.volume*1e6,v.volume*1e6*.87**3))
