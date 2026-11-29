"""Report the original matched comparisons, the independent start and uninterrupted orders."""
import json
from pathlib import Path

study=Path(__file__).resolve().parent
read=lambda target: json.loads(target.read_text())
views={"policy-head","head","grip","eye","source","destination","robot","wide"}
profiles={"control":"Raised + face markers","candidate":"Face markers only"}


def video(d,run,trace):
    locations=[d,study.parent/"nov29-head-rgb-min-tags/route-subset"]
    f=next(p for p in (root/(run+"-views.json") for root in locations) if p.is_file())
    proof=read(f)
    assert proof["run"]==run and proof["trajectory_sha256"]==trace and set(proof["views"])==views
    assert all(v["http"]==206 and v["near_end_frame_decoded"] for v in proof["views"].values())
    return f"http://100.122.29.80:8770/history?run={run}&camera=grip"


def single():
    protocol=read(study/"protocol.json")
    [fresh]=read(study/"prospective.json")["cases"]
    cases=protocol["cases"]+[fresh]
    pairs=[read(study/(str(case["seed"])+".json")) for case in cases]
    text=["# B-pillar transfer without raised optical markers","",
          "The original simulated trim carries three colored balls on stems. They are visible to the camera, add no mass and make no contact with the hand or rack. The candidate removes all 45 balls and all 45 stems across the 15 parts. It uses the four small colored dots on the pickup face to estimate the part pose. The original side paint remains. Both layouts use one head color camera, encoders, an IMU and 13 AprilTag 36h11 signs (seven source, six destination). There are zero printed tags on parts, floor or walls.","",
          "| Start | Part markings | Placed unaided | Dropped | Needed help | Time to stop | Head estimates of part pose |",
          "|---|---|---:|---:|---:|---:|---:|"]
    for pair,case in zip(pairs,cases):
        for key,profile in profiles.items():
            s=pair[key]
            url=video(study,s["run"],s["trajectory_sha256"])
            name="New independent start" if case==fresh else "Previously tested start"
            text.append(f"| {name} {s['seed']} | {profile} | {s['completed']} | {s['drops']} | {s['interventions']} | [{s['elapsed_s']:.2f} s]({url}) | {s['part_fixes'].get('head_part',0)} |")
    text+=["","## Nissan measures",""]
    for key,profile in profiles.items():
        rows=[p[key] for p in pairs]
        successful=", ".join(f"{a['elapsed_s']:.2f} s" for a in rows if a["completed"]) or "none"
        failed=", ".join(f"{a['elapsed_s']:.2f} s" for a in rows if not a["completed"]) or "none"
        latency=[a["hardware"]["policy_update_ms"]["p95"] for a in rows]
        text.append(f"- **{profile}.** {sum(a['completed'] for a in rows)}/3 placed unaided, {sum(a['drops'] for a in rows)}/3 dropped and {sum(a['interventions'] for a in rows)}/3 needed help. Completed cycles: {successful}. Times to stop on failed runs: {failed}. Per-run 95th-percentile controller update: {min(latency):.1f}–{max(latency):.1f} ms.")
    matches=[p for p in pairs if all(p[k]["completed"] for k in profiles)]
    text+=["", "Both setups completed "+str(len(matches))+" of the three matched starts. "+
           " ".join(f"On {p['control']['seed']}, the original took {p['control']['elapsed_s']:.2f} s and the face-only setup took {p['candidate']['elapsed_s']:.2f} s." for p in matches),
           "", "The first two starts informed the design. The third was registered after the first development outcome. These trials test one B-pillar route with visible workpiece features. Factory geometry, surface reflectivity, friction and marking permission remain unmeasured. The G1’s motor commands reproduced exactly from the head pixels, encoders and IMU. The i9-14900K ran vision and policy, and the RTX 5090 ran physics and camera rendering. All six runs had zero new training episodes of every type. All 48 recordings passed their duration and source checks.", "",
           "[Compare the recorded pickups and releases](D08-raised-and-surface.jpg) · [Study protocol](protocol.json) · [Independent start](prospective.json) · [View all trials on the team station](http://100.122.29.80:8770/onboard?test=surface#rack-tests)"]
    contact=read(study/"contacts.json")
    text+=["","## Contact on the source approach","",
           "We examined each fifth motor frame during entry and final reach. A hit means the reconstructed hand or wrist touched a source-rack collider within 0.5 mm. The contact scorer runs after the trial.","",
           "| Start | Part markings | Frames touching the source rack / frames examined |","|---:|---|---:|"]
    for item in contact["runs"]:
        run=item["run"]; key="candidate" if run.startswith(protocol["candidate"]+"-") else "control"
        phases=[item["phases"][p] for p in ("enter","reach")]
        text.append(f"| {run.split('-head-')[0].split('-')[-1]} | {profiles[key]} | {sum(x['contacts'].get('hand_source_rack',0) for x in phases)} / {sum(x['sampled_frames'] for x in phases)} |")
    text+=["","[Per-phase hand, part and rack contacts](contacts.json)"]
    (study/"README.md").write_text("\n".join(text)+"\n")


def shipments():
    d=study/"shipments"
    pairs=read(d/"pairs.json")
    assert len(pairs)==2
    text=["# Two continuous 15-part orders with 13 rack tags","",
          "The G1 starts with all 15 parts at the source. After each placement it continues from its current pose. An operator request ends the order. Both setups use one head RGB camera, joint encoders, the IMU, and seven source-rack and six destination-rack tags. The part markings are the only treatment.","",
          "| Start | Markers on the parts | Placed / tried / ordered | Left untried | Dropped | Needed help | Elapsed |","|---|---|---:|---:|---:|---:|---:|"]
    for pair in pairs:
        for key,name in profiles.items():
            s=pair[key]["score"]
            url=video(d,s["run_id"],s["provenance"]["trajectory_sha256"])
            text.append(f"| {pair['seed']} | {name} | {s['completed_without_help']} / {s['attempted']} / 15 | {15-s['attempted']} | {s['drops']} | {s['operator_interventions']} | [{s['sim_seconds']:.2f} s]({url}) |")
    text+=["","## Outcomes across both shipments",""]
    for key,name in profiles.items():
        scores=[p[key]["score"] for p in pairs]
        n=sum(s["attempted"] for s in scores)
        orders=[r for s in scores for r in s["by_order"] if r["attempted"]]
        success=[r for r in orders if r["accepted"] and not r["operator_intervention"]]
        failures=[r for r in orders if not(r["accepted"] and not r["operator_intervention"])]
        elapsed=lambda rows:", ".join(f"S{r['source']:02d} {r['cycle_seconds']:.2f} s" for r in rows) or "none"
        text.append(f"- **{name}.** {sum(s['completed_without_help']==15 for s in scores)}/2 complete shipments, {len(success)}/{n} attempted parts placed unaided, {sum(s['drops'] for s in scores)}/{n} dropped and {sum(s['operator_interventions'] for s in scores)}/{n} needed help. Successful cycles: {elapsed(success)}. Time on unsuccessful attempts: {elapsed(failures)}.")
    text+=["","Both physical runs of each layout use the same existing shipment seeds on a new optical configuration. The score and sensor-only replay files retain every attempted and unattempted unit. The i9-14900K ran vision and policy, with no new human-video, teleoperation or simulation training episodes. The RTX 5090 ran physics and rendered the cameras. All 32 camera views were verified through their final frames.","",
           "[Matched orders](protocol.json) · [Measured outcomes and sensor replays](pairs.json) · [Watch the shipments](http://100.122.29.80:8770/onboard?test=surface-orders#rack-tests)"]
    (d/"README.md").write_text("\n".join(text)+"\n")


if __name__=="__main__":
    single()
    shipments()
