"""Replay actual head images and robot packets while counting original decisions per exposure."""
from collections import Counter
import hashlib
import json
from unittest.mock import patch
from sim_kitting.fullstack.onboard_replay import replay
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_vision import OnboardVision
from trial import run_folder,spec,study


def observe(seed):
    run=run_folder(spec["candidate"],seed)
    expected={e["t"]:e["rgb_sha256"] for e in json.loads((run/"sensors/exposures.json").read_text())}
    rows={k:{"t":k,"rgb_sha256":v,"head_part_calls":[]} for k,v in expected.items()}
    phase=[None]
    original_update=OnboardPolicy.update
    original_loc=OnboardVision.localize
    original_part=OnboardVision.locate_part
    def update(self,packet,frames):
        phase[0]=self.phase
        return original_update(self,packet,frames)
    def recorded(frame):
        return hashlib.sha256(frame.rgb.tobytes()).hexdigest()==expected.get(frame.timestamp)
    def localize(self,frame,off,rot,surveyed,attitude=None):
        val,ids=original_loc(self,frame,off,rot,surveyed,attitude)
        if recorded(frame):
            r=rows[frame.timestamp]
            assert "localization_fix" not in r
            r.update(phase=phase[0],decoded_tags=sorted(set(ids)&set(surveyed)),localization_fix=val is not None,
                     reprojection_error_px=self.last_reprojection_px)
        return val,ids
    def locate(self,frame,*args,**kwargs):
        val=original_part(self,frame,*args,**kwargs)
        if recorded(frame):
            entry={"phase":phase[0],"pose":val is not None,"method":self.last_part_method}
            if entry not in rows[frame.timestamp]["head_part_calls"]:
                rows[frame.timestamp]["head_part_calls"].append(entry)
        return val
    with patch.object(OnboardPolicy,"update",update),patch.object(OnboardVision,"localize",localize),patch.object(OnboardVision,"locate_part",locate):
        reconstruction=replay(run)
    assert reconstruction["passed"] and reconstruction["max_command_delta"]==0
    assert len(rows)==reconstruction["checked_exposures"] and all("localization_fix" in r for r in rows.values())
    phases={}
    for r in rows.values():
        a=phases.setdefault(r["phase"],Counter());a["head_frames"]+=1;a["accepted_rack_poses"]+=r["localization_fix"]
        a["seen198"]+=198 in r["decoded_tags"];a["seen344"]+=344 in r["decoded_tags"]
        a["frames_with_part_pose_attempt"]+=bool(r["head_part_calls"])
        a["frames_with_part_pose"]+=any(c["pose"] for c in r["head_part_calls"])
    score=json.loads((run/"onboard-score.json").read_text())
    return dict(run=run.name,seed=seed,phases=phases,replay=reconstruction,
                controller_events=score["provenance"]["vision"]["events"],rows=list(rows.values()))


if __name__=="__main__":
    import sys
    for arg in sys.argv[1:]:
        seed=int(arg);d=observe(seed)
        (study/f"optical-decisions-{seed}.json").write_text(json.dumps(d,indent=2,allow_nan=False)+"\n")
