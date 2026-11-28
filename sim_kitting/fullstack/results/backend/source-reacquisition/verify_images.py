"""Replay measured optical images, then score the estimate against the free body."""
import json
from pathlib import Path
import cv2
import mujoco
import numpy as np
from PIL import Image
from sim_kitting.fullstack.blender_model import recorded_model
from sim_kitting.fullstack.compact_cell import cell
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.mounted_rgbd import MountedRGBD, rotation_error


class ImagePair:
    def __init__(self, stem):
        self.rgb=cv2.cvtColor(cv2.imread(str(stem)+'.png'),cv2.COLOR_BGR2RGB)
        self.depth=cv2.imread(str(stem)+'-depth-mm.png',cv2.IMREAD_UNCHANGED).astype(float)/1000
        self.in_depth=False

    def update_scene(self, *args, **kwargs):pass
    def render(self):return self.depth if self.in_depth else self.rgb
    def enable_depth_rendering(self):self.in_depth=True
    def disable_depth_rendering(self):self.in_depth=False


def inspect(folder):
    register_nissan_parts()
    trace=np.load(folder/'trajectory.npz')
    model=recorded_model(folder/'scene.xml');data=mujoco.MjData(model)
    events=[json.loads(line) for line in (folder/'optics/observations.jsonl').read_text().splitlines()]
    original=next((event for event in events if event['event']=='ordinary view missing'),None)
    found=next(event for event in events if event['event']=='source observed')
    camera=found['camera']
    ix=int(np.argmin(abs(trace['time']-found['t'])))
    def set_state(k):
        data.qpos[:]=trace['qpos'][k];mujoco.mj_kinematics(model,data)
        mujoco.mj_camlight(model,data)
    set_state(ix)
    order=json.loads((folder/'summary.json').read_text())['orders'][0]
    recording=ImagePair(folder/'optics'/('01-found-'+camera))
    detector=MountedRGBD.__new__(MountedRGBD)
    detector.model=model;detector.renderer=recording;detector.options=None
    detector.height,detector.width=recording.rgb.shape[:2]
    nominal=cell('source',order['source'])+[0,0,.045]
    # This independent fit uses rack coordinates, printed-mark layout and calibration.
    pose=detector.read(data,camera,nominal,order['family'],np.eye(3))
    assert pose is not None, 'Saved image and mm-quantized depth did not yield a pose'
    position,rotation=pose
    body=model.body(order['unit']).id
    error=float(np.linalg.norm(position-data.xpos[body]))
    angle=float(np.rad2deg(rotation_error(rotation,data.xmat[body].reshape(3,3))))
    wrist=model.camera('grasp_face_depth').id;pelvis=model.body('pelvis').id
    def relative_wrist():
        return data.xmat[pelvis].reshape(3,3).T@(data.cam_xpos[wrist]-data.xpos[pelvis])
    rel_found=relative_wrist();xy=detector._project(position)[0];rx,ry=np.rint(xy).astype(int)
    proof=Image.fromarray(recording.rgb);box=(max(0,rx-85),max(0,ry-68),min(proof.width,rx+85),min(proof.height,ry+68))
    crop=proof.crop(box);crop.save(folder/'optics/flange-detail.png')
    if original:
        start=int(np.argmin(abs(trace['time']-original['t'])))
        set_state(start)
        relative_m=float(np.linalg.norm(relative_wrist()-rel_found))
    else: relative_m=0
    measured=dict(source=order['source']+1,target=order['target']+1,family=order['family'],
                  camera=camera,received_t=found['t'],pose_sample_t=float(trace['time'][ix]),
                  active_search=found['active_search'],first_miss_t=original['t'] if original else None,
                  marker_pixels_reported=found['marker_pixels'],
                  source_fix_error_mm=round(error*1000,2),source_fix_angle_error_deg=round(angle,2),
                  fitted_image_point_px=[int(rx),int(ry)],wrist_travel_world_mm=round(1000*found['wrist_camera_travel_m'],1),
                  wrist_travel_relative_to_pelvis_mm=round(1000*relative_m,1),
                  method='Fit preserved 8-bit RGB and millimetre-quantized depth at the nearest recorded robot pose. Only after fitting, compare the measured pose with the corresponding free part in that simulation state; body truth never drives the scan.')
    (folder/'optics/independent-check.json').write_text(json.dumps(measured,indent=2)+'\n')
    return measured


if __name__=='__main__':
    import sys
    for name in sys.argv[1:]:print(json.dumps(inspect(Path(name))))
