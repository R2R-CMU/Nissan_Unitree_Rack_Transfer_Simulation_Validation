"""Verify matched runs and make the face-only / marker-count comparison readable."""
import json
from pathlib import Path
import re
from xml.etree import ElementTree as ET
from trial import holdout, run_folder, spec, study


def read(path):
    return json.loads(path.read_text())


def features(run):
    geometry = [g.get("name", "") for g in ET.parse(run / "scene.xml").iter("geom")]
    patterns = {"raised_stems": "datum_post[0-9]+", "raised_balls": "inspection_[0-9]+",
                "pickup_face_dots": "boss_dot[0-9]+", "side_paint": "mark-?[0-9]+"}
    return {name: sum(re.fullmatch("part_[0-9]+_" + pat, g) is not None for g in geometry)
            for name, pat in patterns.items()}


def compact(details, media, fig, count):
    films = read(media)
    assert films["run"] == details["run"] and films["trajectory_sha256"] == details["trajectory_sha256"]
    assert len(films["views"]) == 8
    assert all(v["http"] == 206 and v["near_end_frame_decoded"] and abs(v["duration_s"]-details["elapsed_s"]) < .06
               for v in films["views"].values())
    assert len(details["ids"]) == count
    folder = run_folder(details["run"].rsplit("-", 4)[0], details["seed"])
    assert folder.name == details["run"]
    expected = dict(raised_stems=0, raised_balls=0, pickup_face_dots=60, side_paint=30)
    if fig == "raised":
        expected.update(raised_stems=45, raised_balls=45)
    assert features(folder) == expected
    assert details["replay"]["passed"] and details["replay"]["max_command_delta"] == 0
    assert details["depth_frames"] == details["wrist_frames"] == 0
    if details["completed"]:
        assert details["score"]["accepted"] and not details["interventions"] and not details["drops"]
    return dict(seed=details["seed"], run=folder.name, rack_tags=count, part_features=fig,
                features_of_all_15_parts=expected, placed=int(details["score"]["accepted"]),
                unaided=details["completed"], drops=details["drops"], help=details["interventions"],
                outcome=details["stop"], elapsed_s=details["elapsed_s"], active_wall_s=details["active_wall_s"],
                real_time_factor=details["real_time_factor"], successful_cycle_s=details["cycle_if_unaided_s"],
                position_error_mm=details["score"]["position_error_mm"], angle_error_deg=details["score"]["angular_error_deg"],
                tag_fixes=details["tag_fixes"], head_frames=details["head_rgb_count"], part_fixes=details["part_fixes"],
                source_angle_and_translation=details["part_initial_pose"], commands=details["replay"]["ticks"],
                hardware=details["hardware"], training=details["training"], scene_dynamics=details["physical"],
                initial_state_sha256=details["initial_state_hash"], trajectory_sha256=details["trajectory_sha256"],
                views=films["views"], link=f"http://100.122.29.80:8770/history?run={folder.name}&camera=policy-head")


def main():
    all_cases = []
    for index, seed in enumerate(spec["seeds"]):
        candidate = run_folder(spec["candidate"], seed)
        face = read(study / (candidate.name + "-audit.json"))
        rows = []
        for arm, n, records in (("control", 13, holdout / "nov29-surface-cues"), ("candidate", 8, study)):
            raw = face[arm]
            rows.append(compact(raw, records / (raw["run"] + "-views.json"), "face only", n))
        if index < 2:
            reduced = "stock-route-single-bn-" + str(seed) + "-head-rgb-s08"
            raised = read(study.parent / (reduced + "-audit.json"))
            for arm, n, records in (("control", 13, holdout / "nov29-head-rgb-min-tags/route-subset"),
                                    ("candidate", 8, study.parent)):
                raw = raised[arm]
                rows.append(compact(raw, records / (raw["run"] + "-views.json"), "raised", n))
        assert len({r["initial_state_sha256"] for r in rows}) == 1
        assert len({json.dumps(r["scene_dynamics"], sort_keys=True) for r in rows}) == 1
        all_cases.extend(rows)
    assert len(all_cases) == 10 and len({r["run"] for r in all_cases}) == len(all_cases)
    summaries = []
    for count, fig in ((13, "raised"), (8, "raised"), (13, "face only"), (8, "face only")):
        rows = [r for r in all_cases if r["part_features"] == fig and r["rack_tags"] == count
                and r["seed"] in spec["seeds"][:2]]
        summaries.append(dict(tags=count, part_features=fig, trials=len(rows),
                              **{k:sum(r[k] for r in rows) for k in ("placed","unaided","drops","help")},
                              successful_cycles_s=[r["successful_cycle_s"] for r in rows if r["unaided"]]))
    (study / "results.json").write_text(json.dumps(dict(paired_start_summaries=summaries, rows=all_cases), indent=2)+"\n")
    faces = {n:[r for r in all_cases if r["rack_tags"]==n and r["part_features"]=="face only"] for n in (13,8)}
    tally = lambda n,k: sum(r[k] for r in faces[n])
    text = ["# Four dots on the workpiece, fewer signs on the racks","",
       f"Across three simulated transfers of the left B-pillar, 13 rack signs gave {tally(13,'unaided')}/3 unaided completions and eight signs gave {tally(8,'unaided')}/3. The independent physics check found the part seated in D08 on {tally(13,'placed')}/3 and {tally(8,'placed')}/3 attempts, respectively.",
       "", "All three matched starts used the original G1, racks, head RGB camera, encoders and IMU. The part detector tracked four colored face dots, each 3 mm in radius. The part also retained its original end-face paint. Only the five removed fixed rack signs and their map entries differed between the two controller configurations.",
       "", "## Same two starts, four fixture configurations","",
       "| Rack signs | Workpiece target | Seated | Unaided | Dropped | Needed help | Unaided cycle times |",
       "|---:|---|---:|---:|---:|---:|---|"]
    for r in summaries:
        feature_label = "Face dots and three raised markers" if r["part_features"]=="raised" else "Face dots only"
        times=", ".join("%.2f s"%s for s in r["successful_cycles_s"]) or "—"
        text.append(f"| {r['tags']} | {feature_label} | {r['placed']}/2 | {r['unaided']}/2 | {r['drops']}/2 | {r['help']}/2 | {times} |")
    text += ["","The third start compared the two face-only layouts. Its raised eight-sign condition was never run. Every outcome below includes the time from startup to the recorded stop; only unaided completions have a successful cycle time.",
             "", "## Each face-only transfer","",
             "| Starting seed | Rack signs | Seated | Unaided | Drop | Help | Time to outcome | Controller result, with all camera views |",
             "|---|---:|---:|---:|---:|---:|---:|---|"]
    for r in all_cases:
        if r["part_features"]=="face only":
            text.append(f"| {r['seed']} | {r['rack_tags']} | {r['placed']} | {r['unaided']} | {r['drops']} | {r['help']} | {r['elapsed_s']:.2f} s | [{r['outcome'].replace('_',' ')}]({r['link']}) |")
    optical = read(study / "terminal-optics.json")
    for r in faces[8]:
        receipt = optical[r["run"]]
        if r["outcome"] == "head_localization_lost":
            text += ["", f"On seed {r['seed']}, the eight-sign robot stopped after losing its rack position. In the final three seconds, an independent reader detected a rack sign in {receipt['with_sign']} of {receipt['total']} original head images. [Final images and controller timing](terminal-optics.json)"]
    shared=[(control,candidate) for control,candidate in zip(faces[13],faces[8]) if control["unaided"] and candidate["unaided"]]
    if tally(13,"unaided") > tally(8,"unaided") and shared:
        deltas = [a["successful_cycle_s"]-b["successful_cycle_s"] for a,b in shared]
        if all(x>0 for x in deltas):
            text += ["", "Keep the 13 signs for the next rack test. With eight signs, the G1 finished the two common successes " + " and ".join(f"{x:.2f} s" for x in deltas) + " sooner, but the sign reduction also interrupted a carry that succeeded with 13."]
    text += ["","Eight signs reduce the fixture hardware on this one route. These three starts do not establish the minimum markings for other cells or part families. The four face dots are applied features; the experiment did not test bare metal.",
             "", "All ten orders in the comparison have exact motor-command replays and eight verified full-duration recordings. The RTX 5090 ran MuJoCo Warp. The i9-14900K ran the policy. New training episodes were zero for every order.",
             "", "[Predeclared cases](protocol.json) · [Per-order results, measurements and film receipts](results.json)"]
    (study/"README.md").write_text("\n".join(text)+"\n")


if __name__=="__main__":
    main()
