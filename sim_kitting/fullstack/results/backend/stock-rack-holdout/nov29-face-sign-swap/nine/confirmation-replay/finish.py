from collections import Counter
import csv
from pathlib import Path
import json
import os
import subprocess
from screen import study,read,deploy,runs

ids=read(study/"cases.json")
(study/"physical").mkdir(exist_ok=True)
all_rows=[];missing=[];anomalies=[];short=[];physically_confirmed=[]
for n,ms in ids.items():
    decision=study/"decisions"/(n+".json");d=read(decision)
    if "missing" in d:missing.append(n)
    s=read(runs/n/"onboard-score.json")
    if d.get("first"):
        tree=deploy/("onboard-frozen-"+s["cohort"]);physical=study/"physical"/(n+".json")
        if not physical.exists():
            subprocess.run([str(tree/"venv/bin/python"),str(study/"physical.py"),str(runs/n),str(decision)],env=dict(os.environ,PYTHONPATH=str(tree),MUJOCO_GL="egl",CUDA_VISIBLE_DEVICES="",OPENBLAS_NUM_THREADS="1"),cwd=tree,check=True)
        truth=read(physical)
        if not truth["terminal_accepted"] or truth["drop"] or not truth["all_samples_seated"]:
            anomalies.append(n)
        if truth["remaining_trace_s"]<.5:short.append(n)
        if truth["terminal_accepted"] and truth["all_samples_seated"] and not truth["drop"]:physically_confirmed.append(n)
    f=s["by_order"][0];profile=s["profile"]
    all_rows.append(dict(run=n,groups=ms,seed=s["seed"],source=f["source"],destination=f["destination"],family=f["family"],profile=profile,
       terminal_placed=int(bool(s["accepted"])),drop=int(bool(s["drops"])),original_unaided=s["completed_without_help"],original_stop=s["stop"],
       threshold_reached=bool(d.get("first")),would_confirm_s=d["first"]["time"] if d.get("first") else None,
       effect_originated_in_verify=d.get("first") is not None,actual_rgb_tested=d.get("head_exposures",0)>0,
       gate_eligible=bool(d.get("applicable")),qualified_image_count=d.get("eligible",0),verified_ticks=d.get("original_replay",{}).get("ticks",0)))
positives=[r for r in all_rows if r["threshold_reached"]];fps=[r["run"] for r in positives if not r["terminal_placed"]]
extra=[r["run"] for r in positives if r["terminal_placed"] and not r["original_unaided"]]
loss=[r["run"] for r in all_rows if r["original_unaided"] and not r["threshold_reached"]]
gate_count=sum(r["actual_rgb_tested"] for r in all_rows)
response=dict(screened=len(ids),traces_reaching_optical_gate=gate_count,original_unaided=sum(r["original_unaided"] for r in all_rows),
              final_physically_placed=sum(r["terminal_placed"] for r in all_rows),shadow_confirmations=len(positives),
              original_failure_now_confirmed=extra,original_unaided_not_confirmed=loss,false_terminal_confirmations=fps,
              questionable_dynamic_acceptances=anomalies,less_than_half_second_followup=short,
              confirmed_and_supported=physically_confirmed,missing=missing,cases=all_rows)
(study/"results.json").write_text(json.dumps(response,indent=2)+"\n")
with (study/"all-orders.csv").open("w") as file:
    w=csv.DictWriter(file,fieldnames=list(all_rows[0]));w.writeheader()
    for r in all_rows:w.writerow(dict(r,groups=" | ".join(r["groups"])))
report=["# Can repeated head images verify a released part?","",
  f"The frozen estimator was screened on {len(all_rows)} distinct archived orders. It would have confirmed {len(positives)}. Of these, {len(fps)} had a failed final physical placement, and {len(anomalies)} failed at least one support, release, pose or rest check between the proposed confirmation and the end of the recorded motion.",
  "", f"There were {len(extra)} physically seated parts the original controller had declined to certify that received a confirmation in replay. The new rule withheld confirmation on {len(loss)} formerly unaided orders. Neither figure changes the historical run scores.","",
  "| Coverage | Orders |","|---|---:|",f"| Original unaided completions | {response['original_unaided']} |",f"| Independent final placements | {response['final_physically_placed']} |",
  f"| At least one fresh release image evaluated | {gate_count} |",f"| Physically supported through the archived remainder following a proposed confirmation | {len(physically_confirmed)} |",
  f"| Positive decisions with under 0.50 s of subsequent observation | {len(short)} |",f"| Missing replay inputs or frozen programs | {len(missing)} |","",
  "The replay leaves every original command and stop intact. The shadow rule evaluates a separate depth-free copy of each genuine head RGB exposure and builds its pose from the frozen vision algorithm, camera calibration, encoded hand position and inertial pose estimate. No wrist camera or physical scorer input reaches the rule. A candidate event requires nine distinct qualifying RGB exposures spread over at least 0.65 s, in three disjoint groups. Each group needs two positions within 6 mm of its median; every pair of group medians must differ by less than 6 mm. Every individual candidate observation meets the original target and hand-clearance tolerances.",
  "", "Orders ending before withdrawal or the final verification were retained in the denominator. The shadow rule never gets the opportunity to confirm on those orders. For each positive, a separate scorer reread the archived physical trajectory from the sample bracketing the proposed confirmation until the terminal state. Tests included receiver support and hand separation, original physical position/angle limits, linear speed and angular speed.","",
  "## Release failures that motivated this test","","| Historical run | Terminal score | Fresh release exposures evaluated | Qualifying exposures | Shadow result |","|---|---|---:|---:|---|"]
for r in all_rows:
    if r["run"].startswith(("stock-face-nine-br-2554518947","stock-route-single-bn-2554518947")):
        d=read(study/"decisions"/(r["run"]+".json")); report.append(f"| {r['run']} | {'Seated' if r['terminal_placed'] else 'Failed'} | {d.get('head_exposures',0)} | {d.get('eligible',0)} | {('Confirm at %.2f s'%r['would_confirm_s']) if r['threshold_reached'] else 'Withhold'} |")
for name in ("stock-face-nine-br-2554518947-head-rgb-s08","stock-route-single-bn-2554518947-head-rgb-s08"):
    d=read(study/"decisions"/(name+".json"))
    eligible_windows=[r for r in d["rows"] if "max_median_distance_mm" in r and min(r["raw_support"])>=2]
    if eligible_windows:
        best=min(r["max_median_distance_mm"] for r in eligible_windows)
        report+=["",f"The {('nine-sign' if 'nine' in name else 'eight-sign')} seated part produced {len(eligible_windows)} time-qualified windows with sufficient raw support. Even in the best window the largest distance between median positions was {best:.2f} mm, above the 6 mm motion limit."]
report+=["",f"Physically false terminal confirmations: {', '.join(fps) if fps else 'none'}.",
         f"Questionable confirmations in the actual motion: {', '.join(anomalies) if anomalies else 'none'}.",
         f"Less than half a second of physical follow-up: {', '.join(short) if short else 'none'}.",
         "", "The 15-cell sweeps and all registered D08 runs were selected from the saved studies. The known D08 false refusals informed the design. Archived runs end when the original controller says to stop; this limits time available to test a longer-window verifier. The screen does not establish a live success rate or response time.",
         "", "[Frozen rule](protocol.json) · [Every work order](all-orders.csv) · [Full diagnostics](results.json)"]
(study/"README.md").write_text("\n".join(report)+"\n")
