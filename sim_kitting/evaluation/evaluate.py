#!/usr/bin/env python3
"""Run repeatable, observation-based acceptance checks against the real simulator."""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import platform
import sys
import time
import traceback

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT.parent))
from scenarios import Scenario, cases


def read_part(sim):
    """Read the free body's pose, bypassing both policy sensors and outcome flags."""
    import numpy as np
    body = sim.data.body("part")
    return np.copy(body.xpos), np.copy(body.xquat)


def pose_sample(sim, state):
    import numpy as np
    observation = state.get("observed_pose")
    if not observation or observation.get("xyz") is None or observation.get("yaw") is None:
        return None
    xyz, quat = read_part(sim)
    yaw = float(observation["yaw"])
    estimate_quat = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    angle = 2 * math.acos(float(np.clip(abs(quat @ estimate_quat), 0, 1)))
    return {"position_error_mm": 1000 * math.dist(xyz, observation["xyz"]),
            "orientation_error_deg": math.degrees(angle),
            "estimate_xyz": list(observation["xyz"]), "truth_xyz": xyz.tolist(),
            "estimate_yaw": yaw, "truth_quat_wxyz": quat.tolist(),
            "simulation_s": state["sim_time"]}


def contacts_with_part(sim):
    import mujoco
    part_id = sim.model.body("part").id
    contacts = set()
    for c in sim.data.contact[:sim.data.ncon]:
        a, b = map(int, c.geom)
        if sim.model.geom_bodyid[a] != part_id and sim.model.geom_bodyid[b] != part_id:
            continue
        other = b if sim.model.geom_bodyid[a] == part_id else a
        name = mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_GEOM, other)
        contacts.add(name or f"geom:{other}")
    return sorted(contacts)


def fixture_goal(sim, slot):
    """Locate the insertion center from the bench's fixed marker and shelf geometry."""
    import numpy as np
    shelf_top = sim.data.geom("target_shelf").xpos[2] + sim.model.geom("target_shelf").size[2]
    half_height = sim.model.geom("part_grasp_face").size[2]
    try:
        mouth=sim.data.site(f"target_mouth{slot}").xpos
    except KeyError:
        marker=sim.data.geom(f"target_marker{slot}").xpos
        x,y=marker[0]+.090,marker[1]
    else:
        # Drawing dimension: the grasp boss seats 87 mm inside this fixture.
        x,y=mouth[0]+.087,mouth[1]
    return np.array([x,y,shelf_top+half_height])


def guarded_contacts(sim):
    active = []
    for c in sim.data.contact[:sim.data.ncon]:
        pair = [sim.model.geom(int(g)).name or "" for g in c.geom]
        if any(name.startswith("guard_") for name in pair) and c.dist <= .0005:
            active.append(pair)
    return active


def _ids(events, kind):
    return [e for e in events if e["type"] == kind]


DETECTOR = {"missed_grasp": "grasp_not_secure", "persistent_miss": "grasp_not_secure",
            "drop": "lost_grasp", "misplacement": "misplaced_or_missing_part"}


def score_faults(events, evidence):
    injected = _ids(events, "fault_injected")
    detected = _ids(events, "fault_detected")
    # Score each induced *episode* once; report all repeated subevents as well.
    # The simulator may record the injection before the check that observes it.
    following = [e for e in detected if injected and e["time"] >= injected[0]["time"] - 1e-7
                 and e.get("reason") == DETECTOR.get(injected[0]["fault"])]
    def confirmed(sample):
        pads = set(sample["contacts"])
        if sample["reason"] == "misplaced_or_missing_part":
            return sample["target_error_mm"] > 50
        if sample["reason"] in ("grasp_not_secure", "lost_grasp"):
            return not ("pad_thumb" in pads and ("pad_index" in pads or "pad_middle" in pads))
        if sample["reason"] == "fixture_collision":
            return bool(sample["guard_contacts"])
        return False
    confirmed_times = {r["reported_time"] for r in evidence if r["type"] == "fault_detected" and confirmed(r)}
    following = [e for e in following if e["time"] in confirmed_times]
    return {"injection_count": len(injected), "detection_count": len(detected),
            "detection_after_injection": bool(following),
            "first_detection_delay_s": following[0]["time"] - injected[0]["time"] if following else None,
            "unconfirmed_alarm":any(e["time"] not in confirmed_times for e in detected),
            "detected_reasons": [e.get("reason", "") for e in following]}


def execute(case: Scenario, step: float, timeout: float, initial_pose=None, workcell="bench", grip_profile=None, locomotion="carriage"):
    import numpy as np
    from sim_kitting.kitting_sim import KittingSim

    sim = None
    start_wall = time.perf_counter()
    row = asdict(case)
    try:
        simulator=KittingSim
        if locomotion=="coupled":
            from sim_kitting.locomotion.coupled import CoupledSim
            simulator=CoupledSim
        sim = simulator(seed=case.seed, part_type=case.part_type, fault=case.fault,
                         source_slot=case.source_slot, target_slot=case.target_slot, initial_pose=initial_pose,
                         workcell=workcell)
        if grip_profile is not None:
            from sim_kitting.demonstrations.video_grip import apply_to
            apply_to(sim,grip_profile)
        row["workcell"]=workcell
        initial_state = sim.snapshot()
        start_xyz, _ = read_part(sim)
        base_start = np.asarray(initial_state["base_xyz"])
        target = fixture_goal(sim,case.target_slot)
        start_time = float(initial_state["sim_time"])
        passage=None
        if workcell in ("industrial","open_tote"):
            from passage import Opening, PassageAudit
            source_opening=Opening.from_site(sim,"source",case.source_slot)
            target_opening=Opening.from_site(sim,"target",case.target_slot)
            passage=PassageAudit(sim,source_opening,target_opening)
        sample = None
        max_lift = 0.0
        max_base_travel = 0.0
        seen_attempts = 0
        initial_contacts = contacts_with_part(sim)
        physical_drop = False
        last_held_height = None
        release_ordered = False
        floor_contact = False
        event_evidence = []
        attempt_lifts = []
        # Observe raw physics synchronously at existing event timestamps. The hook
        # forwards the original event and never writes physics or controller state.
        log_event=sim.event
        def observe_event(event_name, **fields):
            nonlocal sample,release_ordered
            log_event(event_name,**fields)
            if event_name == "source_observed" and sample is None:
                sample=pose_sample(sim, {"observed_pose":fields,"sim_time":sim.sim_time})
            if event_name=="release" and passage is not None:
                passage.sample(sim,contacts_with_part(sim))
                passage.release(sim)
            if event_name=="release":
                release_ordered=True
            if event_name not in ("fault_injected", "fault_detected", "grasp_attempt",
                            "grasp_verified", "placement_verified", "retry_started", "operator_requested"):
                return
            xyz,_=read_part(sim)
            event_evidence.append({"reported_time":sim.events[-1]["time"],"type":event_name,
                                   "reason":fields.get("reason"),"physics_sample_time":sim.sim_time,
                                   "part_xyz":xyz.tolist(),"target_error_mm":1000*math.dist(xyz,target),
                                   "part_lift_mm":(xyz[2]-start_xyz[2])*1000,
                                   "contacts":contacts_with_part(sim),"guard_contacts":guarded_contacts(sim)})
        sim.event=observe_event
        sim.command("start")
        while True:
            sim.step(step)
            state = sim.snapshot()
            xyz, _ = read_part(sim)
            lifted = float(xyz[2] - start_xyz[2])
            max_lift = max(max_lift, lifted)
            max_base_travel = max(max_base_travel, math.dist(state["base_xyz"], base_start))
            events = state["events"]
            n_attempts = len(_ids(events, "grasp_attempt"))
            if n_attempts > seen_attempts:
                attempt_lifts.extend([0.0] * (n_attempts - seen_attempts))
                seen_attempts = n_attempts
            if attempt_lifts:
                attempt_lifts[-1] = max(attempt_lifts[-1], lifted)
            contacts = contacts_with_part(sim)
            if passage is not None:
                passage.sample(sim,contacts)
            if "floor" in contacts:
                floor_contact = True
            # A drop is loss of a previously lifted part onto the floor or back into
            # the source rack, away from the destination, without fingertip contact.
            pads = sum(n.startswith("pad_") for n in contacts)
            away_from_target = math.dist(xyz[:2], target[:2]) > 0.12
            if (not release_ordered and lifted>=.015 and "pad_thumb" in contacts and
                    ("pad_index" in contacts or "pad_middle" in contacts)):
                last_held_height=float(xyz[2])
            if not release_ordered and not pads and last_held_height is not None and last_held_height-xyz[2]>=.02:
                physical_drop=True
            if (max_lift >= 0.02 and away_from_target and not pads and
                ("floor" in contacts or ("source_shelf" in contacts and lifted < .015))):
                physical_drop = True
            if state["status"] in {"completed", "needs_operator", "failed", "stopped", "estopped"}:
                break
            if state["sim_time"] - start_time >= timeout:
                break
        final_time = float(state["sim_time"])
        # Continue physics after interruption so a released object can hit its support.
        # Never advance the measured task clock or restart the controller here.
        if state["status"] in {"needs_operator", "failed"}:
            for _ in range(25):
                sim.step(.04)
                contacts = contacts_with_part(sim)
                xyz, _ = read_part(sim)
                floor_contact |= "floor" in contacts
                if (not release_ordered and last_held_height is not None and
                        not any(name.startswith("pad_") for name in contacts) and last_held_height-xyz[2]>=.02):
                    physical_drop=True
                if max_lift >= .02 and math.dist(xyz[:2], target[:2]) > .12 and not any(name.startswith("pad_") for name in contacts):
                    physical_drop |= "floor" in contacts or ("source_shelf" in contacts and xyz[2]-start_xyz[2]<.015)
        end_xyz, _ = read_part(sim)
        # Settlement is read from MuJoCo movement and contacts, separate from the controller's status.
        placement_mm = 1000 * math.dist(end_xyz, target)
        address = sim.model.joint("part_free").dofadr[0]
        part_speed = float(np.linalg.norm(sim.data.qvel[address:address+3]))
        support = contacts_with_part(sim)
        target_support = "target_shelf" in support
        released=not any(name.startswith("pad_") for name in support)
        physical_transfer = bool(max_lift >= 0.02 and placement_mm <= 50 and released
                                 and part_speed <= 0.05 and target_support)
        retries = _ids(events, "retry_started")
        failures = _ids(events, "fault_detected")
        # A retry is timed from detection to the first retry transition following it.
        retry_delays = [r["time"] - max(e["time"] for e in failures if e["time"] <= r["time"] + 1e-7)
                        for r in retries if any(e["time"] <= r["time"] + 1e-7 for e in failures)]
        first_attempt_verified = False
        first_attempt = _ids(events, "grasp_attempt")
        if first_attempt:
            end_of_first = first_attempt[1]["time"] if len(first_attempt) > 1 else final_time + 0.01
            first_attempt_verified = any(first_attempt[0]["time"] <= e["time"] < end_of_first
                                         for e in _ids(events, "grasp_verified"))
        audit=passage.result() if passage is not None else None
        walking=state.get("walking_coupling")
        walked=bool(walking and walking.get("waypoint_reached") and not walking.get("walker_fell") and
                    min(walking.get("ground_contacts") or [0])>=2)
        row.update(status=state["status"], phase=state["phase"], timed_out=final_time-start_time >= timeout,
                   pose_sample=sample, cycle_s=final_time-start_time,
                   max_part_lift_mm=max_lift*1000, max_base_travel_m=max_base_travel,
                   base_return_error_mm=1000*math.dist(state["base_xyz"], base_start),
                   initial_xyz=start_xyz.tolist(), final_xyz=end_xyz.tolist(), target_xyz=target.tolist(),
                   final_error_mm=placement_mm, final_part_speed_m_s=part_speed, final_contacts=support,
                   released=released, physical_transfer=physical_transfer,
                   initial_contacts=initial_contacts, physical_drop=bool(physical_drop), floor_contact=bool(floor_contact),
                   event_physics_samples=event_evidence,
                   controller_agrees=(state["status"]=="completed") ==
                                     (physical_transfer and (audit is None or audit["cleared_both_openings"])),
                   transfer_success=state["status"]=="completed" and physical_transfer and
                                    (audit is None or audit["cleared_both_openings"]) and (locomotion!="coupled" or walked),
                   walking_coupling=walking, passage=audit,
                   first_grasp=bool(first_attempt_verified and attempt_lifts and attempt_lifts[0]>=0.02),
                   attempts=seen_attempts, grasp_attempt_lift_mm=[v*1000 for v in attempt_lifts],
                   operator_requested=bool(_ids(events,"operator_requested")),
                   retry_delays_s=retry_delays, events=events, **score_faults(events,event_evidence))
    except Exception as exc:
        row.update(status="evaluation_error", error=f"{type(exc).__name__}: {exc}",
                   error_detail=traceback.format_exc(limit=3), transfer_success=False,
                   first_grasp=False)
    finally:
        if sim is not None:
            sim.close()
    row["wall_s"] = time.perf_counter()-start_wall
    return row


def run_case(args):
    return execute(*args)


def fraction(num, denom):
    if denom == 0:
        return {"n": 0, "passed": num, "fraction": None, "wilson_95": None}
    p = num / denom
    z = 1.95996398454005
    midpoint = (p + z*z/(2*denom))/(1+z*z/denom)
    half = z*math.sqrt(p*(1-p)/denom + z*z/(4*denom**2))/(1+z*z/denom)
    return {"n": denom, "passed": num, "fraction": p, "wilson_95": [max(0,midpoint-half), min(1,midpoint+half)]}


def quantiles(values):
    import numpy as np
    if len(values) == 0:
        return None
    return {name:float(np.percentile(values,x)) for name,x in [('min',0),('p50',50),('p95',95),('max',100)]}


def summarize(rows):
    from scenarios import PART_TYPES
    nominal = [r for r in rows if r["cohort"]=="nominal"]
    induced = [r for r in rows if r["cohort"]=="challenge"]
    denom = len(nominal)
    pose = [r.get("pose_sample") for r in nominal if r.get("pose_sample")]
    def metric(key): return fraction(sum(bool(r.get(key)) for r in nominal),denom)
    return {
        "nominal_transfer":metric("transfer_success"), "nominal_first_grasp":metric("first_grasp"),
        "nominal_per_part":{p:fraction(sum(bool(r.get("transfer_success")) for r in nominal if r["part_type"]==p),
                                         sum(r["part_type"]==p for r in nominal)) for p in PART_TYPES},
        "pose_within_tolerance":fraction(sum(x["position_error_mm"]<=20 and x["orientation_error_deg"]<=10 for x in pose),denom),
        "pose_position_mm":quantiles([x["position_error_mm"] for x in pose]),
        "pose_orientation_deg":quantiles([x["orientation_error_deg"] for x in pose]),
        "placements_within_50mm":fraction(sum(r.get("physical_transfer",False) and r["status"]=="completed" for r in nominal),denom),
        "nominal_placement_mm":quantiles([r["final_error_mm"] for r in nominal if "final_error_mm" in r]),
        "nominal_aperture_crossings":fraction(sum(bool(r["passage"]["cleared_both_openings"]) for r in nominal
                                                  if r.get("passage")),sum(bool(r.get("passage")) for r in nominal)),
        "successful_nominal_cycle_s":quantiles([r["cycle_s"] for r in nominal if r.get("transfer_success")]),
        "induced_followed_by_detection":fraction(sum(bool(r.get("detection_after_injection")) for r in induced),len(induced)),
        "recoverable_grasp_retry_within_5s":fraction(sum(bool(r.get("retry_delays_s")) and
              0 <= r["retry_delays_s"][0] <= 5 and r.get("detection_after_injection",False)
              for r in induced if r["fault"] in ("missed_grasp","persistent_miss")),
              sum(r["fault"] in ("missed_grasp","persistent_miss") for r in induced)),
        "nominal_alarm_trial_upper_bound":fraction(sum(bool(r.get("detection_count")) for r in nominal),denom),
        "nominal_unconfirmed_alarm":fraction(sum(bool(r.get("unconfirmed_alarm")) for r in nominal),denom),
        "nominal_drop_trials":fraction(sum(bool(r.get("physical_drop")) for r in nominal),
                                       sum("physical_drop" in r for r in nominal)),
        "challenge_drop_trials":fraction(sum(bool(r.get("physical_drop")) for r in induced),
                                         sum("physical_drop" in r for r in induced)),
        "nominal_requests_for_help":fraction(sum(bool(r.get("operator_requested")) for r in nominal),denom),
        "challenge_requests_for_help":fraction(sum(bool(r.get("operator_requested")) for r in induced),len(induced)),
        "statuses":{label:dict(Counter(r['status'] for r in group)) for label,group in [('nominal',nominal),('challenge',induced)]},
        "disagrees_with_independent_transfer": [r["case_id"] for r in rows if r.get("controller_agrees") is False],
        "errors": [r["case_id"] for r in rows if r["status"]=="evaluation_error"],
    }


def hashes(locomotion="carriage"):
    import xml.etree.ElementTree as ET
    paths=[*ROOT.glob("kitting_sim*.py"),*list((ROOT/"physics").glob("**/*.py")),
           *list((ROOT/"physics").glob("**/*.xml")),Path(__file__),HERE/"scenarios.py",HERE/"passage.py"]
    paths += list((ROOT/"physics").glob("**/*.json"))
    if locomotion=="coupled":
        paths += [*list((ROOT/"locomotion").glob("*.py")),*list((ROOT/"locomotion").glob("*.xml")),
                  *list((ROOT/"locomotion").glob("*.npz"))]
    robot=ROOT.parent/"robot/groot/vendor/xr_teleoperate/assets/g1/g1_body29_hand14.xml"
    paths += [robot,*list((ROOT/"physics"/"labels").glob("*.png"))]
    paths += [robot.parent/"meshes"/m.attrib["file"] for m in ET.parse(robot).findall(".//asset/mesh")]
    return {str(p.relative_to(ROOT.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(paths))}


def main():
    import datetime
    import mujoco
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--suite", default="industrial-01")
    ap.add_argument("--workcell",default="industrial",choices=("bench","industrial","open_tote"))
    ap.add_argument("--locomotion",default="carriage",choices=("carriage","coupled"))
    ap.add_argument("--nominal-only",action="store_true")
    ap.add_argument("--repeats",default=30,type=int,help="Nominal trials per type; all 20 challenges are also included")
    ap.add_argument("--workers",type=int,default=4)
    ap.add_argument("--step",type=float,default=0.02)
    ap.add_argument("--timeout",type=float,default=100)
    ap.add_argument("--case",help="Run a single case by full ID")
    ap.add_argument("--output",default=str(HERE/"results"/"summary.json"))
    args=ap.parse_args()
    if min(args.repeats,args.workers,args.step,args.timeout)<=0:ap.error("Counts and durations must be positive.")
    selected=cases(args.suite,args.repeats)
    if args.nominal_only:selected=[x for x in selected if x.cohort=="nominal"]
    if args.case is not None:
        selected=[x for x in selected if x.case_id==args.case]
        if not selected:ap.error("Unknown case ID")
    before=hashes(args.locomotion)
    started=time.perf_counter()
    inputs=[(s,args.step,args.timeout,None,args.workcell,None,args.locomotion) for s in selected]
    if args.workers==1:
        rows=list(map(run_case,inputs))
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            rows=list(pool.map(run_case,inputs,chunksize=1))
    after=hashes(args.locomotion)
    if before!=after:raise RuntimeError("Controller, model or evaluator source changed during the run; repeat on frozen inputs")
    report={"suite":args.suite,"workcell":args.workcell,"locomotion":args.locomotion,"utc":datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "wall_s":time.perf_counter()-started,"python":platform.python_version(),
            "mujoco":mujoco.__version__,"host_arch":platform.machine(),"host_os":platform.system(),
            "source_hashes":before, "step_s":args.step,"timeout_s":args.timeout,
            "summary":summarize(rows),"trials":rows}
    path=Path(args.output)
    path.parent.mkdir(parents=True,exist_ok=True)
    trial_path=path.with_name(path.stem+"-trials.jsonl")
    trial_file=trial_path.with_suffix(".tmp")
    trial_file.write_text("".join(json.dumps(r,allow_nan=False)+"\n" for r in report.pop("trials")))
    trial_file.replace(trial_path)
    report["trials_file"]=trial_path.name
    report["trials_sha256"]=hashlib.sha256(trial_path.read_bytes()).hexdigest()
    temp=path.with_suffix(path.suffix+".tmp")
    temp.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    temp.replace(path)
    print(json.dumps(report["summary"],indent=2))
    return int(bool(report["summary"]["errors"]))

if __name__=="__main__":
    raise SystemExit(main())
