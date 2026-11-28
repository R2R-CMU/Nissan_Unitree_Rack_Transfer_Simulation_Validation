#!/usr/bin/env python3
"""Build human-readable acceptance results and a per-job CSV from raw measurements."""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"


def read_json(filename):
    return json.loads((RESULTS / filename).read_text())


def count(metric):
    return f'{metric["passed"]}/{metric["n"]}'


def gate(passed, total, threshold):
    return "Met in simulation" if total and passed / total >= threshold else "Missed"


def result(metric, threshold):
    return gate(metric["passed"], metric["n"], threshold)


def render():
    report = read_json("summary.json")
    controls = read_json("control.json")
    brakes = read_json("brake-diagnostics.json")
    http = read_json("http.json")
    stress = read_json("orientation-stress.json")
    compute = read_json("compute.json")
    video = json.loads((HERE.parent/"demonstrations/results/video_job_result.json").read_text())
    commission = HERE.parent/"commissioning"/"results"
    shift = json.loads((commission/"shift.json").read_text())
    longest=shift.get("longest_intervention_free_s")
    shift_detail=(f' Longest uninterrupted period: {longest/60:.1f} min.' if longest is not None else "")
    h1 = json.loads((commission/"h1_arm_port.json").read_text())
    taught=json.loads((commission/"taught_grasp.json").read_text())
    taught_success=taught["summary"]["nominal_transfer"]
    catalog_file = "industrial_new_part_ui.json" if (commission/"industrial_new_part_ui.json").exists() else "new_part_ui.json"
    catalog = json.loads((commission/catalog_file).read_text())
    trials_file = RESULTS / report["trials_file"]
    assert hashlib.sha256(trials_file.read_bytes()).hexdigest() == report["trials_sha256"]
    trials = [json.loads(s) for s in trials_file.read_text().splitlines()]
    s = report["summary"]
    nominal = [r for r in trials if r["cohort"] == "nominal"]
    challenge = [r for r in trials if r["cohort"] == "challenge"]
    n = len(nominal)
    assert n and len(challenge) == 20
    base = s["nominal_transfer"]
    names = {"air_duct":"Air duct", "a_pillar_trim":"A-pillar trim", "sill_trim":"Sill trim"}
    per_part = s["nominal_per_part"]
    p95 = s["nominal_placement_mm"]["p95"]
    lower,upper=base["wilson_95"]
    cycle = s["successful_nominal_cycle_s"]
    incident = s["induced_followed_by_detection"]
    false_alarms = s["nominal_unconfirmed_alarm"]
    alarms = s["nominal_alarm_trial_upper_bound"]
    sessions=http["samples"]
    starts = [r for r in sessions if r["action"] == "start"]
    stops = [r for r in sessions if r["action"] == "stop"]
    def correct(rows): return sum(r["correct_within_2s"] for r in rows)
    estop=controls["estop"]
    e_rows=[r for r in controls["trials"] if r["command"]=="estop"]
    brake_fails=sorted({r["phase_before"] for r in e_rows if not r["stopped_in_0_5s"]})
    robot_rest=sum(bool(r.get("robot_below_tolerance_at_0_5s")) for r in brakes["trials"])
    pred = "Met in simulation"
    pertype_text = ", ".join(f'{names[p]} {count(v)}' for p,v in per_part.items())
    issues = s["disagrees_with_independent_transfer"]
    single = [r for r in challenge if r["fault"] == "missed_grasp"]
    single_ok = sum(r["transfer_success"] for r in single)
    full = s["placements_within_50mm"]
    endpoints=http.get("autonomous_endpoints",[])
    accuracy_count=correct(sessions+endpoints)
    accuracy_total=len(sessions+endpoints)
    dec = [("End-to-end task, ≥90% with a video-trained policy","Partial",
             f'One human grasp video supplied three finger-closure targets, completing {count(taught_success)} separate transfers. The arm path and task logic are still hand-authored. A full manipulation policy learned from Nissan footage remains open. [Taught-grasp results](../commissioning/results/taught_grasp.json)'),
           ("Source pose, ≤20 mm and ≤10° on ≥90%",result(s["pose_within_tolerance"],.9),
            f'{count(s["pose_within_tolerance"])} met both. P95 errors were {s["pose_position_mm"]["p95"]:.2f} mm and {s["pose_orientation_deg"]["p95"]:.2f}°.'),
           ("Grasp success, ≥90%",result(s["nominal_first_grasp"],.9),
            f'{count(s["nominal_first_grasp"])} first attempts reached a confirmed grip and lifted the part ≥20 mm.'),
           ("All parts placed within 50 mm",result(full,1),
            f'{count(full)} released, stationary and touching the target shelf within 50 mm, with a completed work order. P95 final position error {p95:.2f} mm.'),
           ("Median cycle ≤1.5× human median","Open",
            f'{cycle["p50"]:.2f} simulated s per successful transfer. To meet the ratio, the matched human median must be at least {cycle["p50"]/1.5:.2f} s. Nissan still needs to measure it.'),
           ("Respond to start and stop within 2 s on ≥90%",
            pred if correct(starts)/len(starts)>=.9 and correct(stops)/len(stops)>=.9 else "Missed",
            f'{correct(starts)}/{len(starts)} starts and {correct(stops)}/{len(stops)} ordinary stops confirmed via loopback HTTP.'),
           ("Detect 20/20 induced failures, ≤5% false alarms",
            pred if incident["passed"]==20 and false_alarms["fraction"]<=.05 else "Missed",
            f'{count(incident)} challenge episodes had the right alarm and independent physical evidence. {count(false_alarms)} nominal jobs raised an uncorroborated alarm; {count(alarms)} raised any alarm.'),
           ("Begin retry within 5 s of a failed grasp on ≥90%",result(s["recoverable_grasp_retry_within_5s"],.9),
            f'{count(s["recoverable_grasp_retry_within_5s"])} failed-grasp episodes began retry within the time limit. {single_ok}/{len(single)} single misses recovered. Persistent misses allow one retry, then request help.'),
           ("Correct status within 2 s on ≥90%",gate(accuracy_count,accuracy_total,.9),
            f'{accuracy_count}/{accuracy_total} API observations across control transitions and observed autonomous endpoints. The test ends at the HTTP response; browser painting time is unmeasured.'),
           ("≥90% transfer success per required part type",
            pred if all(v["fraction"]>=.9 for v in per_part.values()) else "Missed",pertype_text+'. One requested destination per transfer.'),
           ("Halt all motion ≤0.5 s after every emergency stop",
            pred if estop["within_0_5s"]==estop["trials"]==controls["planned_trials_per_command"] else "Missed",
            f'{estop["within_0_5s"]}/{estop["trials"]} whole-scene cases reached sustained rest. Robot joints were below threshold at 0.5 s in {robot_rest}/{len(brakes["trials"])} replays; the free part can still move. {estop["latch_held"]}/{estop["trials"]} kept the stop latched. [Residual-motion traces](results/brake-diagnostics.json)'),
           ("≥1 full shift between failures","Simulated evidence" if shift["completed_duration"] and not shift["incidents"] else "Missed in simulation",
            f'The {shift.get("workcell","open-rack")} run logged {shift["elapsed_sim_hours"]:.2f} simulated hours out of an assumed {shift["assumed_shift_hours"]} h shift and completed {shift["passed"]}/{shift["attempted"]} orders with {shift["incidents"]} incidents.{shift_detail} Nissan shift length and wear remain open. [Shift trace](../commissioning/results/shift.json)'),
           ("Non-expert adds a new part in <1 shift without code","Partial",
            f'The operator UI commissioned a fourth proxy and tested it on the {catalog.get("workcell","bench")} fixture. A timed non-expert study on a new Nissan part remains open. [UI check](../commissioning/results/{catalog_file})'),
           ("One battery charge with only human oversight","Open","Battery power, thermal limits, balance and hardware runtime need measurement on the robot."),
           ("Added cameras, mounts and cables ≤2.0 kg","Open","The simulated rack sensors have no weighed robot-mounted camera, cabling or mounts."),
           ("One hand or gripper for ≥3 part types",
            pred if all(v["passed"]>0 for v in per_part.values()) else "Missed",
            "The same right Dex3 model and contact pads handled the three proxy parts."),
           ("Second robot, interface-only changes","Partial",
            f'An H1-2 arm and a simulated Dex3 flange adapter completed {h1["passed"]}/{h1["attempted"]} transfers on the {h1.get("workcell","open-rack")} carriage. Whole-body portability and hardware commissioning remain open. [H1-2 trials](../commissioning/results/h1_arm_port.json)')]
    trace={"suite":report["suite"],"workcell":report.get("workcell"),"requirements_source":
           "https://docs.google.com/presentation/d/1gtRIofdPWwfYBMCiMwOYFFP9W3UkoIiIdXHnja5niCo/edit?slide=id.h28fea2cb583688ea_1_12",
           "requirements":[{"criterion":req,"status":status,"evidence":evidence} for req,status,evidence in dec]}
    (RESULTS/"requirements.json").write_text(json.dumps(trace,indent=2)+"\n")
    lines=["# Rack-kitting simulation results","",
           f'The code policy completed **{count(base)}** nominal transfers, with {count(s["nominal_drop_trials"])} dropped parts and {count(s["nominal_requests_for_help"])} jobs requesting an operator. Each part type ran {next(iter(per_part.values()))["n"]} times. Treating the seeded jobs as independent gives a descriptive 95% Wilson interval of {100*lower:.1f}%–{100*upper:.1f}% on nominal success. It covers the tested fixture and starting poses.',"",
           "## Nissan’s five proposed measures","",
           "The November meeting specifies what to measure. The numerical pass criteria in the next table are the team’s December slide targets.","",
           "| Measure | Nominal jobs | Challenge jobs or scope |","|---|---|---|",
           f'| Dropped parts | {count(s["nominal_drop_trials"])} | {count(s["challenge_drop_trials"])} in the deliberately faulted cohort. Each job carries one part. |',
           f'| Human intervention | {count(s["nominal_requests_for_help"])} requested help | {count(s["challenge_requests_for_help"])} requested help on a faulted job. No person supplied assistance during the unattended bench run. |',
           f'| Task time | Median {cycle["p50"]:.2f} s, P95 {cycle["p95"]:.2f} s on completed jobs | Simulated work-order start through return home, sampled every {report["step_s"]:.2f} s. Fixed phase durations account for repeat timing. |',
           f'| Training episodes by type | Default code: 0 human video, 0 teleoperation, 0 simulated training episodes. Taught finger closure: 1 human video, 0 teleoperation. | A separate calibrated human tabletop clip supplied a job and {video["synthetic_fixture"]["correctly_decoded"]}/{video["synthetic_fixture"]["slot_color_cases"]} synthetic videos decoded correctly. [Video experiment](../demonstrations/results/video_job_result.json) |',
           f'| Inference compute | Default supported rack motion: {report["host_os"]} {report["host_arch"]} CPU, 0 model calls | Median {compute["runtime_cpu_s_per_job"]["p50"]:.2f} CPU seconds per simulated job. The optional walking controller uses a pretrained gait. NVIDIA RTX 5090 and Jetson AGX Orin hardware still need profiling. [CPU profile](results/compute.json) |',
           "", "## December design requirements","","| Requirement | Result | Evidence or next measurement |","|---|---|---|"]
    lines.extend("| "+" | ".join(row)+" |" for row in dec)
    if report.get("workcell")=="industrial":
        passages=[r["passage"] for r in nominal if r.get("passage")]
        rise=[r["max_center_rise_before_exit_mm"] for r in passages if r["source_exit_s"] is not None]
        depth=[r["release"]["front_depth_mm"] for r in passages if r["release"] is not None]
        lines += ["","## Through the rack opening","",
                  f'The complete part crossed the front of the source tote and the requested covered destination in {count(s["nominal_aperture_crossings"])} nominal jobs. The evaluator checks the body of the part against the width and height of each opening at {report["step_s"]*1000:.0f} ms intervals and requires the trailing edge to clear the face before release.',
                  f'Peak lift before full extraction was {max(rise):.1f} mm. At release, the least insertion depth of any tested part’s trailing edge was {min(depth):.1f} mm.' if rise and depth else "Raw traces identify missing crossings and early releases.",
                  "", "The fixture uses the tote and dunnage-rack references for its physical layout. Dimensions, workpiece shapes and contact materials are engineering assumptions. The active transfers use three compartments at one working height."]
    top_file=RESULTS/"open_tote/summary.json"
    if top_file.exists():
        top=json.loads(top_file.read_text())
        metrics=top["summary"]
        tote_rows=[json.loads(x) for x in (top_file.parent/top["trials_file"]).read_text().splitlines()]
        rim=[r["passage"]["minimum_above_tote_front_mm"] for r in tote_rows if r["cohort"]=="nominal" and r.get("transfer_success")]
        top_stop=json.loads((top_file.parent/"control.json").read_text())["estop"]
        tight=metrics["successful_nominal_cycle_s"]
        cycle_text=f'{tight["p50"]:.2f} s' if tight else "no completed trials"
        lines += ["","## Open-top tote variant","",
                  f'The robot must lift the entire part above the tote rim before pulling it across the solid front wall, then insert it through the covered destination. Independent successes: {count(metrics["nominal_transfer"])}. Median cycle: {cycle_text}. {count(metrics["induced_followed_by_detection"])} challenge episodes produced a physically corroborated alarm. [Complete open-top results and traces](results/open_tote/summary.json)',
                  f'The narrowest measured clearance over the front wall on a successful transfer was {min(rim):.1f} mm. {top_stop["within_0_5s"]}/{top_stop["trials"]} moving emergency-stop trials reached sustained whole-scene rest within 0.5 s. [Open-top braking traces](results/open_tote/control.json)' if rim else "No successful full-height crossing was measured."]
    walk_file=RESULTS/"walking/summary.json"
    if walk_file.exists():
        walk=json.loads(walk_file.read_text())
        walks=[json.loads(line) for line in (walk_file.parent/walk["trials_file"]).read_text().splitlines()]
        walking_success=walk["summary"]["nominal_transfer"]
        reach=sum(bool((r.get("walking_coupling") or {}).get("waypoint_reached")) for r in walks)
        falls=sum(bool((r.get("walking_coupling") or {}).get("walker_fell")) for r in walks)
        lines += ["","## Walking during the loaded aisle transfer","",
                  f'Separately, {count(walking_success)} jobs completed with a free-base walking simulation driving the rack controller’s horizontal motion during the loaded carry. The walker reached {reach}/{len(walks)} assigned waypoints and fell {falls} times. Scoring also requires two steps from each foot, the correct slot, both aperture crossings and fingertip release. The walking world bears equivalent ballast; the rack world supplies vertical support and simulated part–hand contacts. [Current walking trials](results/walking/summary.json) · [Earlier walking trials](results/development/walking-01/summary.json)']
    lines += ["", "## What the failures mean","", "| Deliberate fault | Detected with physical evidence | Completed without help | Requested an operator |",
              "|---|---:|---:|---:|"]
    for group in ("missed_grasp","persistent_miss","drop","misplacement"):
        subset=[r for r in challenge if r["fault"]==group]
        lines += [f'| {group.replace("_"," ")} | {sum(r["detection_after_injection"] for r in subset)}/{len(subset)} | {sum(r["transfer_success"] for r in subset)}/{len(subset)} | {sum(r["operator_requested"] for r in subset)}/{len(subset)} |']
    lines += ["",f'Controller success status disagreed with the independent release/contact/position check on {len(issues)} of {len(trials)} trials. Trial IDs and synchronous contact observations are in the raw data.',"",
              f'In a separate stress test, {stress["successes"]}/{stress["tests"]} transfers completed with start offsets of 20 mm and 28 mm and angles of ±15°, ±30° and ±60°. The acceptance suite samples up to 12 mm and 18 mm of offset and ±8.6°. [Cases by angle](results/orientation-stress.json)',"",
              "A 0.2 s timeout failed the transfer check. Scoring a completed job against the neighboring slot also failed. Disabling source observations produced an operator request before the first grasp. Feeding the observer an impossible route through the roof or through the solid tote wall also failed. [Covered-rack controls](results/negative-controls.json) · [Tote controls](results/open_tote/negative-controls.json)","",
              "## Test boundaries","",
              "Each nominal type covers all nine origin/destination pairs with randomized starting pose. Fixed simulated RGB-D sensing uses color features and known rack calibration. A motorized carriage represents movement between racks. Walking, balancing, uncontrolled lighting, occlusion and actual Nissan part geometry require separate tests.",
              "",f'Placement uses an independent target derived from the rack marker and shelf. The evaluator checks free-body motion, fingertip release and final target shelf contact. Emergency-stop tests check all joints and the free part. Rest means ≤{1000*controls["linear_tolerance_m_s"]:.0f} mm/s and ≤{controls["angular_tolerance_rad_s"]:.2f} rad/s, held for ≥{controls["rest_observation_s"]:.1f} s; simulated time keeps advancing while stopped.',
              "",f'Release **{report["suite"]}** used MuJoCo {report["mujoco"]} and Python {report["python"]}. [Protocol](PROTOCOL.md) · [Machine-readable requirements](results/requirements.json) · [Summary and source hashes](results/summary.json) · [Per-job CSV](results/trials.csv) · [Raw trial events](results/summary-trials.jsonl) · [Physical braking traces](results/control.json) · [Operator interface observations](results/http.json) · [Team requirements, slide 4](https://docs.google.com/presentation/d/1gtRIofdPWwfYBMCiMwOYFFP9W3UkoIiIdXHnja5niCo/edit?slide=id.h28fea2cb583688ea_1_12)']
    (HERE/"RESULTS.md").write_text("\n".join(lines)+"\n")
    fields=("case_id","cohort","seed","part_type","source_slot","target_slot","fault","status","transfer_success",
            "first_grasp","physical_drop","operator_requested","final_error_mm","cycle_s","attempts","detection_after_injection","unconfirmed_alarm")
    with (RESULTS/"trials.csv").open("w",newline="") as h:
        w=csv.DictWriter(h,fieldnames=fields,extrasaction="ignore");w.writeheader();w.writerows(trials)


if __name__=="__main__":
    render()
