"""Compare rack localization strategies at the same offset and initial conditions."""
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import numpy as np
from .physics import RackJob

def episode(case):
    mode,seed=case
    job=RackJob(seed=seed,use_navigation=True)
    nav=job.nav
    nav.pose[:2]+=[-.035,.13]
    if mode=='odometry_only':
        nav.close()
    if mode=='covered_camera':
        # An opaque cover gives the detector a real uniform input on every frame.
        class Opaque:
            def __init__(self,renderer):
                self.renderer=renderer
            def update_scene(self,*args,**kwargs): pass
            def render(self): return np.full((360,480,3),96,dtype=np.uint8)
            def close(self): self.renderer.close()
        nav.renderer=Opaque(nav.renderer)
    while job.status=='running': job.step()
    r=job.summary()
    nav.close()
    return {'mode':mode,'seed':seed,'success':r['success'],'end':r['final_phase'],
            'sim_s':r['t'],'position_error_m':r['error_m'],'camera_fixes':r['navigation']['optical_fixes'],
            'base_xy_error_p95_m':r['navigation']['lateral_pose_p95_m']}

if __name__=='__main__':
    seeds=(55,555,5555)
    with ProcessPoolExecutor(3,mp_context=multiprocessing.get_context('spawn')) as pool:
        rows=list(pool.map(episode,[(mode,s) for s in seeds for mode in ('camera_and_odometry','odometry_only','covered_camera')]))
    out=Path(__file__).with_name('results')/'navigation-ablation.json'
    out.write_text(json.dumps({'scope':'Native MuJoCo, Unitree gait, center air duct, assumed initial base xy offset -35/+130 mm applied to the estimate only.','rows':rows},indent=2)+'\n')
    print([(r['mode'],r['success'],r['end']) for r in rows])
