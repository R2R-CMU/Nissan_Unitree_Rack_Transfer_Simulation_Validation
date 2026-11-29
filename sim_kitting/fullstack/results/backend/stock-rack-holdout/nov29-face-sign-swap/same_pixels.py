"""Compare tag maps on an unchanged 13-sign optical/inertial recording."""
from hashlib import sha256
import json
from unittest.mock import patch

import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_vision import OnboardVision, surveyed_tag_corners
from trial import run_folder,spec,study


def recalculate(seed):
    path=run_folder(spec["reference"],seed)
    expected={r["t"]:r["rgb_sha256"] for r in json.loads((path/"sensors/exposures.json").read_text())}
    estimators={k:OnboardVision() for k in ("baseline_ids","fixed_marker_ids")}
    row_maps={k:set(spec[k]) for k in estimators}
    original=OnboardVision.localize
    orig_update=OnboardPolicy.update
    current=[None];rows=[];seen=set()
    def update(self,sample,frames):
        current[0]=self.phase
        return orig_update(self,sample,frames)
    def observe(self,frame,offset,rotation,surveyed,attitude=None):
        pose,ids=original(self,frame,offset,rotation,surveyed,attitude)
        if sha256(frame.rgb.tobytes()).hexdigest()!=expected.get(frame.timestamp):return pose,ids
        assert frame.timestamp not in seen
        seen.add(frame.timestamp)
        r={"t":frame.timestamp,"phase":current[0],"visible13":sorted(set(ids)&set(surveyed)),
           "reference_fix":pose is not None,"implied_pose":{}}
        for k in estimators:
            sub={i:v for i,v in surveyed.items() if i in row_maps[k]}
            projected,decoded=original(estimators[k],frame,offset,rotation,sub,attitude)
            result={"seen":sorted(set(decoded)&set(sub)),"fix": projected is not None}
            if projected is not None: result["xyz"]=np.asarray(projected).tolist()
            r["implied_pose"][k]=result
        rows.append(r)
        return pose,ids
    with patch.object(OnboardPolicy,"update",update),patch.object(OnboardVision,"localize",observe):
        confirmation=replay(path)
    assert confirmation["passed"] and confirmation["max_command_delta"]==0 and seen==set(expected)
    survey=surveyed_tag_corners()
    counts={}
    for k in estimators:
        h=[r["implied_pose"][k] for r in rows]
        counts[k]=dict(frames=len(h),one_or_more=sum(bool(x["seen"]) for x in h),two_or_more=sum(len(x["seen"])>1 for x in h),fixes=sum(x["fix"] for x in h))
    return dict(run=path.name,calibration_sha256=sha256((path/"robot-calibration.xml").read_bytes()).hexdigest(),
                poses_from_real_camera_calibration_and_packet_imu=True,counts=counts,
                removed_and_reinstated_survey_m={i:np.asarray(survey[i]).tolist() for i in (198,344)},
                motor_replay=confirmation,rows=rows)


if __name__=="__main__":
    for seed in spec["seeds"]:
        output=study/f"relocalized-{seed}.json"
        if not output.exists():output.write_text(json.dumps(recalculate(seed),indent=2)+"\n")
