"""Score actual body and camera movement under a nominal hold and under an active look."""
from pathlib import Path
import json
import sys
import mujoco
import numpy as np
study=Path(__file__).resolve().parent
model=mujoco.MjModel.from_xml_path(str(Path(sys.argv[1])/'scene.xml'));data=mujoco.MjData(model)
with np.load(study.parents[1]/'support_check/trajectory.npz') as state:initial=state['qpos'][-2].copy()
def posture(q):
    data.qpos[:]=q;mujoco.mj_forward(model,data)
    camera=data.cam('g1_head_rgb'); pelvis=data.body('pelvis')
    return (camera.xpos.copy(),camera.xmat.reshape(3,3).copy(),pelvis.xpos.copy(),
            data.site('grasp_center').xpos.copy(),data.body('part_09').xpos.copy())
base=posture(initial);summary={}
for branch in ('stationary','look_and_withdraw'):
    with np.load(study/branch/'trajectory.npz') as tr:
        end=posture(tr['qpos'][-1])
        values=[posture(q) for q in tr['qpos'][::4]]
    def degrees(r):return np.degrees(np.arccos(np.clip((np.trace(r)-1)/2,-1,1)))
    summary[branch]=dict(head_translation_mm=round(1000*float(np.linalg.norm(base[0]-end[0])),1),
                         head_rotation_deg=round(float(degrees(base[1].T@end[1])),1),
                         largest_pelvis_travel_xy_mm=round(1000*max(np.linalg.norm(base[2][:2]-v[2][:2]) for v in values),1),
                         initial_hand_to_part_mm=round(1000*float(np.linalg.norm(base[3]-base[4])),1),
                         final_hand_to_part_mm=round(1000*float(np.linalg.norm(end[3]-end[4])),1),
                         largest_part_travel_mm=round(1000*max(np.linalg.norm(base[4]-v[4]) for v in values),1))
(study/'measured-motion.json').write_text(json.dumps(summary,indent=2)+'\n')
print(summary)
