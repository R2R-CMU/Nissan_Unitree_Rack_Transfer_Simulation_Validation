"""Shadow optical gate. Actions and terminations always come from the archived policy."""
from collections import deque
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch
import sys,json
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_vision import OnboardVision
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.compact_cell import YAW,world
from sim_kitting.fullstack.physics import rz

folder,out=map(Path,sys.argv[1:]); rows=[];used=set();window=deque(maxlen=9);first=None
wanted={i["t"]:i["rgb_sha256"] for i in json.loads((folder/"sensors/exposures.json").read_text()) if i["camera"]=="head"}
original=OnboardPolicy._release_observation
shadow=OnboardVision()

def wrapper(robot):
    global first
    frame=robot.camera_frames.get("head")
    if frame is not None and frame.timestamp not in used and sha256(frame.rgb.tobytes()).hexdigest()==wanted.get(frame.timestamp):
        t=frame.timestamp;used.add(t)
        cam=robot.data.cam("g1_head_rgb")
        expected=world("target",robot.dest); rotation=rz(YAW["target"])@robot.place_rotation
        extracted=shadow.locate_part(replace(frame,depth=None),cam.xpos.copy(),cam.xmat.reshape(3,3).copy(),robot.part_type,expected,rotation,unit=robot.orders[robot.order_index].get("serial"))
        r=dict(t=t,controller_s=float(robot.clock),phase=robot.phase,pose_available=extracted is not None,eligible=False)
        if extracted is not None:
            pt,R=extracted
            norm=float(np.linalg.norm(pt-expected));angle=float(np.degrees(np.arccos(np.clip((np.trace(rotation.T@R)-1)/2,-1,1))))
            hand=float(np.linalg.norm(pt-robot.data.site_xpos[robot.tool_id]))
            ok=norm<.045 and angle<=20.0 and hand>.13
            r.update(xyz=pt.tolist(),error_mm=norm*1000,angle_deg=angle,hand_distance_mm=hand*1000,
                     eligible=bool(ok),method=shadow.last_part_method)
            if not ok:window.clear()
            else:
                if window and t-window[-1][0]>.4:window.clear()
                window.append((t,pt.copy()))
        while window and t-window[0][0]>2.0:window.popleft()
        if r["eligible"] and robot.phase=="verify_placement" and len(window)==9 and t-window[0][0]>=.65:
            xyz=np.array([v for _,v in window]).reshape((3,3,3));center=np.median(xyz,axis=1)
            residual=np.linalg.norm(xyz-center[:,None,:],axis=2)
            support=np.count_nonzero(residual<.006,axis=1)
            distance=np.linalg.norm(center[:,None,:]-center[None,:,:],axis=2)
            r.update(window_from=float(window[0][0]),raw_support=support.tolist(),max_median_distance_mm=float(distance.max()*1000))
            if np.all(support>=2) and distance.max()<.006 and first is None:
                first={"time":r["controller_s"],"exposure":t,"window":[float(x[0]) for x in window],
                       "support_per_median":support.tolist(),"largest_median_distance_mm":r["max_median_distance_mm"]}
        rows.append(r)
    return original(robot)

with patch.object(OnboardPolicy,"_release_observation",wrapper):
    receipt=replay(folder)
assert receipt["passed"] and receipt["max_command_delta"]==0
assert all(not r.get("method") or "depth" not in r["method"].lower() for r in rows)
out.write_text(json.dumps(dict(run=folder.name,applicable=True,head_exposures=len(rows),eligible=sum(r["eligible"] for r in rows),
    first=first,original_replay=receipt,rows=rows),indent=2)+"\n")
