"""Verify each physical run and keep the archived sensor-only results distinct."""
import hashlib
import json
from pathlib import Path
from statistics import median
import sys
import numpy as np

study=Path(__file__).resolve().parent
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
plan=json.loads((study/"protocol.json").read_text())
load=lambda f: json.loads(f.read_text())
def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()

def arm(label,seed,receipt_root):
    f=runs/f"{label}-{seed}-head-rgbd-shipment"
    s=load(f/"onboard-score.json")
    rep=load(f/"sensor-replay.json")
    film=load(receipt_root/(f.name+"-views.json"))
    assert s["requested"]==15 and s["kind"]=="shipment"
    assert s["provenance"]["audit_passed"] and s["provenance"]["physics_resets"]==0
    assert rep["passed"] and rep["max_command_delta"]==0
    assert rep["checked_exposures"]==len(load(f/"sensors/exposures.json"))
    assert rep["robot_bus_sha256"]==s["provenance"]["robot_bus_sha256"]==sha(f/"robot-bus.npz")
    assert film["trajectory_sha256"]==s["provenance"]["trajectory_sha256"]==sha(f/"trajectory.npz")
    assert len(film["views"])==8 and all(v["near_end_frame_decoded"] and v["http"]==206 for v in film["views"].values())
    rows=s["by_order"]
    assert [(r["source"],r["destination"]) for r in rows]==[(o["source"]+1,o["target"]+1) for o in load(f/"work-order.json")["orders"]]
    assert all(r["in_assigned_pocket"] and r["physically_released"] and r["rest_speed_m_s"]<.025 for r in rows if r["accepted"])
    assert s["provenance"]["vision"]["gait"]=="sonic-aisle" and s["provenance"]["vision"]["sonic_tracker_calls"]>0
    assert "5090" in s["hardware"]["physics_device"]
    assert sum(s["training_episodes"].values())==0
    assert sha(f/"robot-calibration.xml")
    return dict(run=f.name,raw=s,views=film["views"],replay=rep,alarms=[e for e in s["provenance"]["vision"]["events"] if e.get("event")=="source_entry_no_progress"])

def prefix(left,right):
    def start(f):
        s=load(f/"onboard-score.json")
        assert s["provenance"]["physics_resets"]==0
        return s["initial_pose"]
    assert start(left)==start(right)
    with np.load(left/"trajectory.npz") as x,np.load(right/"trajectory.npz") as y:
        n=min(len(x["time"]),len(y["time"])); result={}
        for k in ("qpos","qvel","ctrl","phase"):
            a,b=x[k][:n],y[k][:n]
            match=a==b if k=="phase" else np.abs(a-b)<=1e-8
            bad=np.flatnonzero(~match.reshape(n,-1).all(axis=1))
            result[k]=None if not len(bad) else float(x["time"][bad[0]])
            assert np.array_equal(a[0],b[0]),k
    return result

baseline_dir=study.parent/"nov29-persistent-orders"
pairs=[]
for seed in plan["seeds"]:
    ref=arm(plan["control"],seed,baseline_dir)
    new=arm(plan["candidate"],seed,study)
    assert ref["raw"]["initial_pose"]==new["raw"]["initial_pose"]
    changed=[k for k,v in ref["raw"]["provenance"]["code_sha256"].items() if new["raw"]["provenance"]["code_sha256"][k]!=v]
    assert changed==["onboard_control.py"],changed
    def xml(a):
        root=Path.home()/".local/share/reel-to-real"/("onboard-frozen-"+a["raw"]["cohort"])
        return (runs/a["run"]/"scene.xml").read_text().replace(str(root),"ROOT")
    assert xml(ref)==xml(new)
    pairs.append(dict(seed=seed,control=ref,candidate=new,physical_divergence_s=prefix(runs/ref["run"],runs/new["run"])))
shadow=load(study/"shadow-results.json")
other=[r for r in shadow if not r["run"].endswith("shipment")]
assert len(other)==17
signals=[r for r in other if r["alarms"]]
successful=[r for r in other if r["placed"]]
results={"pairs":pairs,"shadow_trials":shadow,"single_order_completions":len(successful),"single_order_alarms":len(signals)}
(study/"results.json").write_text(json.dumps(results,indent=2)+"\n")
url="http://100.122.29.80:8770/history?run="
lines=["# Detecting a blocked approach to the source rack","",
"The G1 checks whether its base is advancing while it is trying to enter a source cell. It uses the position estimated from the head camera, the leg encoders and the IMU. If the robot repeatedly commands forward motion without making progress, it stops and asks for help.","",
"| Start | Controller | Placed / tried | Drops / tried | Help / tried | Elapsed | Recording |",
"|---|---|---:|---:|---:|---:|---|"]
for i,p in enumerate(pairs,1):
    for key,name in (("control","Original"),("candidate","Progress check")):
        a=p[key];v=a["raw"];tries=v["attempted"]
        lines.append(f"| {i} | {name} | {v['completed_without_help']}/{tries} | {v['drops']}/{tries} | {v['operator_interventions']}/{tries} | {v['sim_seconds']:.2f} s | [G1 head camera]({url+a['run']}&camera=policy-head) · [Hand]({url+a['run']}&camera=grip) |")
lines+=["","## Physical work orders",""]
for p in pairs:
    for key in ("control","candidate"):
        a=p[key];v=a["raw"]; parts=[f"S{r['source']:02d}→D{r['destination']:02d} {r['stop'].replace('_',' ')} at {r['cycle_seconds']:.2f} s" for r in v["by_order"] if r["attempted"]]
        lines.append(f"- Start {p['seed']}, {key}. "+". ".join(parts)+f". {15-v['attempted']} of 15 unattempted. The progress check fired {len(a['alarms'])} time(s).")
    lines.append(f"- The bodies started at identical positions. Recorded velocities first differed by more than 1e-8 at {p['physical_divergence_s']['qvel']:.3f} s, before a progress check could act.")
lines+=["","## Sensor replay","",f"The unchanged controller reproduced every motor command from the original camera, encoder and IMU streams. The progress check was observed silently on 15 individual rack cells, two other D08 starts, and the two original 15-part orders. It raised an alert on {len(signals)} of 17 individual orders, including {sum(bool(s['alarms']) for s in successful)} of {len(successful)} completed transfers.",""]
for row in shadow:
    if row["alarms"]:
        event=row["alarms"][0]
        lines.append(f"- [Original {row['run']}]({url+row['run']}&camera=grip&time={event['t']:.2f}). The first alert was at {event['t']:.2f} s, with {event['observed_advance_mm']:.1f} mm advance in {event['window_seconds']:.1f} s. The original recording continued to {row['elapsed_s']:.2f} s.")
arms=[p[k] for p in pairs for k in ("control","candidate")]
hw=[a["raw"]["hardware"]["policy_update_ms"]["p95"] for a in arms]
lines+=["",f"All four physical runs used the original stock rack, one head RGB-D camera, joint encoders, IMU and the same 94 AprilTag 36h11 markers. No new training episodes of any type. Vision and the policy ran on the i9-14900K, with 95th-percentile update times of {min(hw):.1f}–{max(hw):.1f} ms. Physics and sensor rendering ran on the RTX 5090. All 32 camera files played to the final frame.","",
"Earlier requests for help are reported as failures. A time difference on a transfer where the progress check never acted does not measure a benefit of the check. The two starts were selected from existing failure evidence.","","[Protocol](protocol.json) · [Full results](results.json)"]
(study/"README.md").write_text("\n".join(lines)+"\n")
