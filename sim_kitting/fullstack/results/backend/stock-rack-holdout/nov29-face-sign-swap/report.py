"""Summarize measured cold starts, authentic optical evidence, and terminal films."""
import json
from pathlib import Path
from trial import holdout,run_folder,spec,study


def read(p):
    return json.loads(p.read_text())


def main():
    raw=read(study/"raw-pixels.json")
    optics=read(study/"swapped-raw-pixels.json")
    original=holdout/"nov29-one-tag-coverage/face-only"
    records=[]
    for seed in spec["seeds"]:
        case=read(study/(run_folder(spec["candidate"],seed).name+"-audit.json"))
        previous=read(original/(run_folder(spec["control"],seed).name+"-audit.json"))
        assert previous["control"]==case["control"]
        old,new=previous["candidate"],case["candidate"]
        for name in ("seed","initial_pose","initial_state_hash","part_initial_pose","vision_proprioception","policy_options","physical","gait"):
            assert old[name]==new[name],name
        assert set(old["ids"])-set(new["ids"])=={198} and set(new["ids"])-set(old["ids"])=={344}
        sources=[name for name in old["code_hashes"] if old["code_hashes"][name]!=new["code_hashes"][name]]
        assert len(sources)==1 and sources[0].endswith("onboard_vision.py")
        for arm,details,location in (("13 signs",case["control"],holdout/"nov29-surface-cues"),("Original eight",old,original),("Revised eight",new,study)):
            film=read(location/(details["run"]+"-views.json"))
            assert film["trajectory_sha256"]==details["trajectory_sha256"]
            assert len(film["views"])==8 and all(v["http"]==206 and v["near_end_frame_decoded"] for v in film["views"].values())
            assert details["replay"]["passed"] and details["replay"]["max_command_delta"]==0 and details["depth_frames"]==details["wrist_frames"]==0
            pose=details["score"]
            records.append(dict(seed=seed,arm=arm,run=details["run"],placed=int(pose["accepted"]),unaided=details["completed"],
                                drops=details["drops"],help=details["interventions"],elapsed_s=details["elapsed_s"],outcome=details["stop"],
                                cycle_if_unaided_s=details["cycle_if_unaided_s"],wall_s=details["active_wall_s"],rtf=details["real_time_factor"],
                                seat_mm=pose["position_error_mm"],seat_deg=pose["angular_error_deg"],head_fixes=details["tag_fixes"],
                                part_fixes=details["part_fixes"],head_frames=details["head_rgb_count"],marker_ids=details["ids"],
                                exact_motor_ticks=details["replay"]["ticks"],hardware=details["hardware"],training=details["training"],trajectory=details["trajectory_sha256"],
                                recordings=film["views"],url=f"http://100.122.29.80:8770/history?run={details['run']}&camera=policy-head"))
    groups={}
    for arm in ("13 signs","Original eight","Revised eight"):
        group=[r for r in records if r["arm"]==arm]
        groups[arm]=dict(trials=len(group),**{k:sum(r[k] for r in group) for k in ("placed","unaided","drops","help")},
                         successful_cycle_s=[r["cycle_if_unaided_s"] for r in group if r["unaided"]],
                         completions_per_sim_min=sum(r["unaided"] for r in group)*60/sum(r["elapsed_s"] for r in group))
    seeds=spec["seeds"]
    fits={k:read(study/f"relocalized-{k}.json")["counts"] for k in seeds}
    design=raw["control"]["rows"]
    oldmap=set(spec["baseline_ids"]);newmap=set(spec["fixed_marker_ids"])
    def lost(i):
        repl=oldmap-{i}|{344}
        return sum(bool(set(r["seen"])&oldmap) and not bool(set(r["seen"])&repl) for r in design)
    removal={str(i):lost(i) for i in sorted(oldmap)}
    assert [i for i in oldmap if not lost(i)]==[198]
    new=groups["Revised eight"]
    text=["# Moving one rack sign during the D08 carry","",
      f"The revised eight-sign layout seated {new['placed']}/2 parts and completed {new['unaided']}/2 transfers unaided. The original eight completed {groups['Original eight']['unaided']}/2, and the 13-sign layout completed {groups['13 signs']['unaided']}/2. These are two matched starts of the same left B-pillar.",
      "", "The only change was to exchange two signs at the receiving rack. Sign 198 was an 85 mm square on the front face, centered 460 mm above the floor. Sign 344 is a 42 mm square on an existing horizontal surface, centered 566 mm above the floor. The racks kept the same collision geometry. Each workpiece kept four small face dots and its end-face paint. The controller used one head RGB camera, joint encoders and the IMU.",
      "", "## Why these two positions","",
      "The original eight-sign robot last saw sign 199 at 19.82 s. It then lost sight of every sign until it stopped at 26.22 s. The same-start 13-sign robot saw 344 next to 199 at 19.68 s and 19.82 s, and saw it again at 20.38 s. The two walks had begun to diverge, so these observations motivated a physical test. They could not establish what sign 344 would have looked like from the failed robot's position.",
      "", "On the design run's original 13-sign images, replacing 198 was the only choice that preserved at least one sign in every frame already covered by the original eight. The original G1 head images were 640 × 360 pixels with a 42° vertical field of view. The detector used the original pixel values. To test whether those detections supported a pose estimate, we also replayed the recorded camera calibration and IMU packets through the normal localization code.",
      "", "![Original head-camera images during the sign handoff](carry-head-views.jpg)",
      "", "## Full rack transfers","", "| Seed | Layout | Seated | Unaided | Drop | Help | Time to outcome | Recording |","|---|---|---:|---:|---:|---:|---:|---|"]
    for r in records:
        text.append(f"| {r['seed']} | {r['arm']} | {r['placed']} | {r['unaided']} | {r['drops']} | {r['help']} | {r['elapsed_s']:.3f} s | [{r['outcome'].replace('_',' ')}]({r['url']}) |")
    text += ["","Over the two recorded attempts, unaided transfers per active simulated minute were " + ", ".join(f"{g['completions_per_sim_min']:.2f} with {arm.lower()}" for arm,g in groups.items()) + ". This rate includes time spent on failed attempts and excludes resetting the workcell or waiting for an operator."]
    for r in records:
        if r["arm"]!="Revised eight" or r["outcome"]!="orientation_unobserved":continue
        obs=optics[str(r["seed"])]["rows"]
        tail=[f for f in obs if f["t"]>=obs[-1]["t"]-3]
        v=read(run_folder(spec["candidate"],r["seed"])/"onboard-score.json")["provenance"]["vision"]
        guard=next(e for e in reversed(v["events"]) if e.get("event")=="orientation_unobserved")
        text += ["", f"The revised layout recovered the development start, but the G1 stopped before inserting the part on the regression start. It could still see a rack sign in {sum(bool(f['seen']) for f in tail)} of the final {len(tail)} images. The controller checked {guard['distinct_exposures']} distinct exposures and could not confirm the held part's orientation. Keep the 13-sign reference for the next evaluation."]
    text += ["","## Camera measurements","","| Frozen 13-sign recording | Estimates using original eight | Estimates using revised eight | Frames with two or more signs, original → revised |",
        "|---|---:|---:|---:|"]
    for seed,v in fits.items():
        a,b=v["baseline_ids"],v["fixed_marker_ids"]
        text.append(f"| {seed} | {a['fixes']}/{a['frames']} | {b['fixes']}/{b['frames']} | {a['two_or_more']} → {b['two_or_more']} |")
    for seed in seeds:
        obs=optics[str(seed)]["rows"]
        during=[r for r in obs if r["phase"]=="carry"]
        visible=[r for r in during if 344 in r["seen"]]
        details=f" The first and last sightings occurred at {visible[0]['t']:.2f} and {visible[-1]['t']:.2f} s." if visible else ""
        text+=["",f"During the revised robot's carry on seed {seed}, the actual head camera decoded sign 344 in {len(visible)} of {len(during)} exposures.{details}"]
    text+=["","The failed start informed the choice of sign. The second start tests for a regression. A second independently drawn set of starts would be needed to estimate a success rate or separate the treatment from run-to-run physics variation.","","Offline estimates used exactly the same camera exposures and IMU samples for both maps. The full orders in the first table used real MuJoCo Warp dynamics with the altered signs installed. A failure's time to outcome is not a successful cycle time.","",
           "All six records contain their complete head-camera footage and seven synchronized observer views. Every motor command was reproduced from recorded onboard inputs. The RTX 5090 ran physics and camera rendering. The i9-14900K ran the policy. New training episodes were zero.",
           "", "[Predeclared test](protocol.json) · [Raw design images and detections](raw-pixels.json) · [Revised sign detections](swapped-raw-pixels.json) · [Physical scores and verified films](results.json)"]
    (study/"README.md").write_text("\n".join(text)+"\n")
    (study/"results.json").write_text(json.dumps(dict(conditions=groups,number_of_design_frames_covered_lost_by_removing_sign=removal,same_pixel_estimates=fits,cases=records),indent=2)+"\n")


if __name__=="__main__":
    main()
