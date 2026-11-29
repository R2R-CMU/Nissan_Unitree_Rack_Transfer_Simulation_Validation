"""Screen the actual terminal head images and robot-only optical inspection geometry."""
from pathlib import Path
import json,sys
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_top_empty import HeadSerial,depth_survey
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import local

study=Path(__file__).resolve().parent
source=Path(sys.argv[1]); sample=study.parent/'support_check'
m=mujoco.MjModel.from_xml_path(str(source/'scene.xml'));d=mujoco.MjData(m)
g=m.body('part_09').id
expected,attitude=target_point(m,g,8,'upper_hatch_finisher')
reader=HeadSerial(); mapped=surveyed_tag_corners()
images=sample/'sensors'; rows=json.loads((images/'exposures.json').read_text())
with np.load(sample/'trajectory.npz') as t:times,qs=t['time'],t['qpos']
notes=[]
for row in rows:
    f=camera_frame(images,row); i=int(np.argmin(abs(times-f.timestamp)))
    assert abs(times[i]-f.timestamp)<1e-4
    d.qpos[:]=qs[i];mujoco.mj_forward(m,d)
    camera=d.cam('g1_head_rgb');wrist=d.site('grasp_center')
    quad,ids,_=reader.reader.detector.detectMarkers(f.rgb)
    ids=[] if ids is None else list(map(int,ids.flat))
    eye=depth_survey(f,mapped,reader.reader.detector)
    pose=reader.locate(f,*eye,'upper_hatch_finisher','part_09',expected,attitude) if eye is not None else None
    def uv(point):
        rel=(point-camera.xpos)@camera.xmat.reshape(3,3)
        return np.round([320+f.intrinsics()[0,0]*rel[0]/-rel[2],180-f.intrinsics()[1,1]*rel[1]/-rel[2]],1).tolist()
    notes.append(dict(t=f.timestamp,ids=ids,rack_fix=eye is not None,part_ids=sorted(set(ids)&{440,441,444}),part_fix=pose is not None,
                      input_pose_error_mm=round(float(1000*np.linalg.norm(pose[0]-expected)),1) if pose else None,
                      scored_target_pixel=uv(d.xpos[g]),scored_hand_pixel=uv(wrist.xpos),scored_hand_distance_mm=round(float(1000*np.linalg.norm(wrist.xpos-d.xpos[g])),1)))
(study/'recorded-visibility.json').write_text(json.dumps(notes,indent=2)+'\n')
print([(r['t'],r['rack_fix'],r['part_ids'],r['scored_target_pixel'],r['scored_hand_distance_mm']) for r in notes[-4:]])
