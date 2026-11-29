"""Preserve the stock final placement gate while recording the measured sample distances."""
from pathlib import Path
import json
import sys
from unittest.mock import patch
import numpy as np
from sim_kitting.fullstack.onboard_control import OnboardPolicy
from sim_kitting.fullstack.onboard_replay import replay
run,out=map(Path,sys.argv[1:])
rows={}; original=OnboardPolicy._placement_stable

def observe(p):
    stable=original(p)
    if p.phase=="verify_placement" and np.isfinite(p.release_last_exposure):
        candidates=p.release_samples[-3:]
        differences=(1000*np.linalg.norm(np.diff(candidates,axis=0),axis=1)).tolist() if len(candidates)>1 else []
        rows[float(p.release_last_exposure)]=dict(controller_s=float(p.clock),count=len(p.release_samples),
            consecutive_differences_mm=differences,stable=bool(stable),last_positive_age_s=float(p.clock-p.last_release_fix) if np.isfinite(p.last_release_fix) else None)
    return stable

with patch.object(OnboardPolicy,"_placement_stable",observe):
    confirmation=replay(run)
assert confirmation["passed"] and confirmation["max_command_delta"]==0
sets=[r for r in rows.values() if len(r["consecutive_differences_mm"])==2]
out.write_text(json.dumps(dict(run=run.name,threshold_mm=6,three_pose_checks=len(sets),
        smallest_observed_peak_displacement_mm=min((max(r["consecutive_differences_mm"]) for r in sets),default=None),
        passed=sum(r["stable"] for r in rows.values()),sensor_replay=confirmation,rows=rows),indent=2)+"\n")
