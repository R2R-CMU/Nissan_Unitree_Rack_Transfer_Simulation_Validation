"""Compare stored source S04 → D05 head exposures and contact geometry without stepping physics."""
import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

from sim_kitting.fullstack.onboard_labels import PrintedPartReader, _face_corners, _faces
from sim_kitting.fullstack.onboard_replay import camera_frame
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.onboard_top_empty import optical_fit
from sim_kitting.fullstack.onboard_vision import surveyed_tag_corners


def inspect(folder):
    scene = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data = mujoco.MjData(scene)
    trace = np.load(folder/'trajectory.npz')
    bus = np.load(folder/'robot-bus.npz')
    events = json.loads((folder/'onboard-score.json').read_text())['provenance']['vision']['events']
    target = scene.body('part_04').id
    goal, _ = target_point(scene, target, 4, 'back_door_finisher')
    wrist = scene.body('right_wrist_yaw_link').id
    pelvis = scene.body('pelvis').id
    geometry = [scene.geom(i).name for i in range(scene.ngeom)]
    body = [scene.body(i).name for i in scene.geom_bodyid]
    windows = defaultdict(list)
    sample = []
    for i, (time, qpos, phase) in enumerate(zip(trace['time'], trace['qpos'], trace['phase'])):
        data.qpos[:] = qpos
        mujoco.mj_kinematics(scene, data)
        mujoco.mj_comPos(scene, data)
        mujoco.mj_collision(scene, data)
        seen = set()
        t = round(float(time), 3)
        for c in data.contact[:data.ncon]:
            if c.dist >= 0:
                continue
            for a, b in (c.geom, c.geom[::-1]):
                name = geometry[b]
                if scene.geom_bodyid[a] == target:
                    if body[b].startswith('right_hand_'):
                        finger = body[b].split('_')[2]
                        seen |= {'hand', finger}
                    elif body[b] == 'right_wrist_yaw_link':
                        seen.add('wrist')
                    elif name == 'floor' or name.startswith(('source_', 'target_')):
                        seen.add('part:' + name)
                if scene.body_rootid[scene.geom_bodyid[a]] == pelvis and name.startswith(('target_', 'source_')):
                    seen.add('robot:' + body[a] + '/' + name)
                if body[a].startswith('right_hand_') and scene.body_rootid[scene.geom_bodyid[b]]==pelvis:
                    if not (body[b].startswith('right_hand_') or body[b]=='right_wrist_yaw_link'):
                        seen.add('hand_against_robot:' + body[a] + '/' + body[b])
        if 'thumb' in seen and ('index' in seen or 'middle' in seen):
            seen.add('opposed_fingers')
        for key in seen:
            slots = windows[key]
            if slots and i == slots[-1][2]+1:
                slots[-1][1:] = [t, i]
            else:
                slots.append([t, t, i])
        sample.append(dict(t=t, phase=str(phase), z_m=round(float(data.xpos[target,2]),4),
                           wrist_distance_mm=round(float(np.linalg.norm(data.xpos[target]-data.xpos[wrist])*1000),1),
                           distance_to_d05_mm=round(float(np.linalg.norm(data.xpos[target]-goal)*1000),1)))
    windows = {k:[pair[:2] for pair in values] for k,values in windows.items()}

    images = folder/'sensors'
    reader = PrintedPartReader()
    known = surveyed_tag_corners()
    layout = {415+j:_face_corners(face) for j,face in enumerate(_faces('back_door_finisher'))}
    observations = []
    for exposure in json.loads((images/'exposures.json').read_text()):
        if exposure['camera'] != 'head':
            continue
        frame = camera_frame(images, exposure)
        corners, ids, _ = reader.detector.detectMarkers(frame.rgb)
        detected = {} if ids is None else {int(k):c.reshape(4,2) for k,c in zip(ids.flat,corners)}
        pose = optical_fit(detected,layout,frame.depth,frame.intrinsics(),(.28,3.))
        observations.append(dict(t=round(frame.timestamp,3), file=exposure['rgb'],part_ids=sorted(detected.keys() & layout.keys()),
                                 pose_fit=pose is not None, rack_ids=sorted(detected.keys() & known.keys())))
    joint_names=[scene.joint(int(i)).name for i in scene.actuator_trnid[:,0]]
    fingers=[i for i,name in enumerate(joint_names) if name.startswith('right_hand_')]
    readings=[]
    for sec in [26.459,31.078,35.0,36.16,36.30,36.42,36.50,36.60,36.92,37.20]:
        i=np.abs(bus['time']-sec).argmin()
        readings.append(dict(t=round(float(bus['time'][i]),3), commanded_rad=bus['command'][i,fingers].round(5).tolist(),
                             measured_rad=bus['position'][i,fingers].round(5).tolist(),
                             velocity_rad_s=bus['velocity'][i,fingers].round(4).tolist()))
    return dict(run=folder.name, sampled_hz=50, scope='Archived contact geometry with negative separation; no force estimate. Time bounds are sampled at 20 ms. Optical fits use only recorded head RGB-D; inferred poses between exposures are not camera observations.',
                hashes={p:sha256((folder/p).read_bytes()).hexdigest() for p in ['trajectory.npz','work-order.json','sensors/exposures.json']},
                controller_events=events, contact_windows=windows, truth_samples=sample, head=observations,
                actuated_fingers=[joint_names[i] for i in fingers], finger_samples=readings)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--frames',type=Path,help='Save six original controller exposures at their actual timestamps.')
    args=parser.parse_args()
    audit=inspect(args.run)
    args.output.write_text(json.dumps(audit,separators=(',',':'))+'\n')
    if args.frames:
        tiles=[]
        for wanted in (25.939,29.419,31.078,36.42,36.92,50.946):
            row=min(audit['head'],key=lambda r:abs(r['t']-wanted))
            src=cv2.imread(str(args.run/'sensors'/row['file']))
            tile=cv2.copyMakeBorder(src,0,40,0,0,cv2.BORDER_CONSTANT,value=(22,22,22))
            ids=', '.join(map(str,row['part_ids'])) if row['part_ids'] else 'none'
            cv2.putText(tile,f"Head {row['t']:.3f} s | S04 serial: {ids}",(8,src.shape[0]+28),
                        cv2.FONT_HERSHEY_SIMPLEX,.7,(246,246,246),1,cv2.LINE_AA)
            tiles.append(tile)
        if not cv2.imwrite(str(args.frames),np.vstack([np.hstack(tiles[:3]),np.hstack(tiles[3:])])):
            raise OSError('Could not save head-camera frames')


if __name__=='__main__':
    main()
