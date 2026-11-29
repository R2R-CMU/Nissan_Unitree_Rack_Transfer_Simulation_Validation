"""Publish the three full nine-marker orders beside their matched baseline measurements."""
import json
import re
from xml.etree import ElementTree as ET
from trial import holdout,run_folder,spec,study


def read(path):
    return json.loads(path.read_text())


def normalize(d,film,arm):
    r=d["score"]
    proof=read(film)
    assert proof["trajectory_sha256"]==d["trajectory_sha256"] and len(proof["views"])==8
    assert all(m["http"]==206 and m["near_end_frame_decoded"] and abs(m["duration_s"]-d["elapsed_s"])<.045 for m in proof["views"].values())
    assert d["replay"]["passed"] and d["replay"]["max_command_delta"]==0
    return dict(seed=d["seed"],arm=arm,markers=len(d["ids"]),marker_ids=d["ids"],run=d["run"],placed=int(r["accepted"]),
                unaided=d["completed"],drops=d["drops"],help=d["interventions"],elapsed_s=d["elapsed_s"],
                cycle_if_unaided_s=d["cycle_if_unaided_s"],stop=d["stop"],seat_mm=r["position_error_mm"],seat_deg=r["angular_error_deg"],
                active_wall_s=d["active_wall_s"],rtf=d["real_time_factor"],trajectory=d["trajectory_sha256"],
                ticks=d["replay"]["ticks"],exposures=d["head_rgb_count"],tag_fixes=d["tag_fixes"],part_fixes=d["part_fixes"],
                training=d["training"],hardware=d["hardware"],recordings=proof["views"],
                url=f"http://100.122.29.80:8770/history?run={d['run']}&camera=policy-head")


def main():
    rows=[];phases={}
    original=holdout/"nov29-one-tag-coverage/face-only"
    arms=["13 signs","Original eight","Revised eight","Nine combined"]
    for index,seed in enumerate(spec["seeds"]):
        received=run_folder(spec["candidate"],seed)
        nine=read(study/(received.name+"-audit.json"))
        old=read(original/(run_folder(spec["control"],seed).name+"-audit.json"))
        assert nine["control"]==old["control"]
        series=[(arms[0],nine["control"],holdout/"nov29-surface-cues"),(arms[1],old["candidate"],original)]
        if index<2:
            swapped=read(study.parent/(run_folder(spec["swapped"],seed).name+"-audit.json"))
            assert swapped["control"]==nine["control"]
            series.append((arms[2],swapped["candidate"],study.parent))
        series.append((arms[3],nine["candidate"],study))
        for arm,detail,location in series:
            for k in ("seed","initial_pose","part_initial_pose","initial_state_hash","physical","gait","vision_proprioception","policy_options","training"):
                assert detail[k]==nine["candidate"][k],k
            if arm!=arms[3]:
                delta=[k for k,v in detail["code_hashes"].items() if nine["candidate"]["code_hashes"].get(k)!=v]
                assert len(delta)==1 and delta[0].endswith("onboard_vision.py"),delta
            assert detail["depth_frames"]==detail["wrist_frames"]==0
            rows.append(normalize(detail,location/(detail["run"]+"-views.json"),arm))
        assert set(nine["candidate"]["ids"])==set(spec["baseline_ids"])|set(spec["swapped_ids"])
        names=[g.get("name","") for g in ET.parse(received/"scene.xml").iter("geom")]
        assert sum(bool(re.fullmatch("part_[0-9]+_boss_dot[0-9]+",n)) for n in names)==60
        assert not any(re.fullmatch("part_[0-9]+_(datum_post|inspection_)[0-9]+",n) for n in names)
        o=read(study/f"optical-decisions-{seed}.json")
        assert o["replay"]==nine["candidate"]["replay"]
        phases[str(seed)]={"phases":o["phases"],"events":o["controller_events"]}
    assert len(rows)==11 and len({v["run"] for v in rows})==11
    groups={}
    for arm in arms:
        r=[v for v in rows if v["arm"]==arm]
        groups[arm]=dict(trials=len(r),seeds=[v["seed"] for v in r],
             **{k:sum(v[k] for v in r) for k in ("placed","unaided","drops","help")},
             cycle_times_s=[v["cycle_if_unaided_s"] for v in r if v["unaided"]],
             completions_per_active_sim_min=60*sum(v["unaided"] for v in r)/sum(v["elapsed_s"] for v in r))
    doc=dict(conditions=groups,cases=rows,phase_evidence=phases)
    (study/"results.json").write_text(json.dumps(doc,indent=2)+"\n")
    n=groups[arms[3]];ref=groups[arms[0]];eight=groups[arms[1]]
    text=["# Keeping both receiving-rack signs","",
       f"The G1 completed {n['unaided']}/3 left B-pillar transfers without help using nine fixed signs, compared with {ref['unaided']}/3 with 13 and {eight['unaided']}/3 with the original eight. The nine-sign layout had {n['drops']} drops and requested help on {n['help']}/3 attempts.",
       "", "Both receiving-rack signs are present in this test. The ninth sign adds the small horizontal print, 344, to the original eight. Relative to the other eight-sign arrangement, the ninth sign restores the larger front print, 198. The floor, walls and all 15 parts carried no printed tags. Every part kept four small colored dots on its pickup face and its end-face paint.",
       "", "## Matched transfers","","| Starting seed | Layout | Seated | Unaided | Drops | Needed help | Time to outcome | Recording |",
       "|---|---|---:|---:|---:|---:|---:|---|"]
    for r in rows:
        text.append(f"| {r['seed']} | {r['arm']} | {r['placed']} | {r['unaided']} | {r['drops']} | {r['help']} | {r['elapsed_s']:.3f} s | [{r['stop'].replace('_',' ')}]({r['url']}) |")
    text+=["","| Layout | Orders | Independent placements | Unaided completions | Drops | Requests for help | Unaided / active sim minute |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for a,n in groups.items():
        text.append(f"| {a} | {n['trials']} | {n['placed']} | {n['unaided']} | {n['drops']} | {n['help']} | {n['completions_per_active_sim_min']:.2f} |")
    text+=["", "The revised eight-sign layout has two runs. Its third starting pose was never tested. The rate counts completed orders per minute of active simulation, including unsuccessful attempts; workcell resets and waiting for an operator are outside that clock.",
           "", "## What the head camera measured","",
           "| Starting seed | Head exposures during carry | Accepted rack positions during carry | Frames with sign 198 / 344 | Observed part poses / images checked during carry | Estimated orientation error before inserting |",
           "|---|---:|---:|---:|---:|---:|"]
    for seed,d in phases.items():
        carry=d["phases"].get("carry",{})
        attempts=carry.get("frames_with_part_pose_attempt",0);seen=carry.get("frames_with_part_pose",0)
        orientation=next((e for e in d["events"] if e.get("event")=="measured_placement_orientation"),None)
        result=(f"{orientation['error_deg']:.2f}° from wrist encoders + last image" if orientation else "unconfirmed")
        text.append(f"| {seed} | {carry.get('head_frames',0)} | {carry.get('accepted_rack_poses',0)} | {carry.get('seen198',0)} / {carry.get('seen344',0)} | {seen} / {attempts} | {result} |")
    for r in rows:
        if r["arm"]!="Nine combined" or not r["placed"] or r["unaided"]:continue
        rel=read(study/(r["run"]+"-release-check.json"));verify=[k for k in rel["rows"] if k["phase"]=="verify_placement"]
        f=phases[str(r["seed"])]["phases"]["verify_placement"]
        text+=["",f"On seed {r['seed']}, the physical scorer found the part released, {r['seat_mm']:.2f} mm and {r['seat_deg']:.2f}° from its target. The G1 still requested help. During final verification it localized on {f['accepted_rack_poses']} of {f['head_frames']} camera exposures, but confirmed a release on only {sum(x['decision'] is True for x in verify)} of {len(verify)} distinct exposures. [Recorded release checks]({r['run']}-release-check.json)"]
        stability=read(study/(r["run"]+"-release-stability.json"))
        best=stability["smallest_observed_peak_displacement_mm"]
        if best is not None:
            text+=["",f"The controller requires three camera-based part positions with each change under {stability['threshold_mm']:.0f} mm. Its best three-position check had a largest change of {best:.2f} mm. [Stability checks by exposure]({r['run']}-release-stability.json)"]
    text+=["", "The pose counts come from rerunning the frozen controller on its original head images, joint encoder and IMU packets. An orientation estimate can also come from propagating a previous visual observation using measured wrist motion. Each case's optical decision file records those events and references its exact source image hashes.",
           "", "The two original starts motivated the trial. The third had been selected in an earlier study, and its reference outcomes were known. This tests one part family on one route. A larger mixed-cell test is needed before choosing a minimum number of rack signs.","",
           "Every order has an exact motor-command replay and eight full-duration recordings. The RTX 5090 ran MuJoCo Warp physics and the head-camera renderer; the i9-14900K ran policy inference. New training episodes were zero for every run.",
           "", "[Predeclared nine-sign layout and seeds](protocol.json) · [Scores, camera evidence and film checks](results.json)"]
    (study/"README.md").write_text("\n".join(text)+"\n")


if __name__=="__main__":
    main()
