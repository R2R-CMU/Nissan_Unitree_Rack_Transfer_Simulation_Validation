"""Build the team station's matched-trial tables from scored, fully recorded work orders."""
import argparse
import fcntl
import hashlib
from html import escape
import json
import os
from pathlib import Path
from statistics import median
import re
import tempfile
from urllib.parse import urlencode

study=Path(__file__).resolve().parent
archive=study.parent
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
groups=[
 ("tag-count-all","49 or 13 signs across the full rack","nov29-13-tag-full-rack",("49 fixed signs","13 rack signs"),"The G1 received the same 15 transfers with both sign layouts. It used AprilTag 36h11 signs, one head color camera, encoders and an IMU. The part markings stayed the same. Each row starts a separate order."),
 ("nine-orders","Continuous 15-part orders with nine rack signs","nov29-face-sign-swap/nine/shipments",("13 rack signs","Nine rack signs"),"The robot starts with 15 parts across three families. It carries on from its current pose after each placement. A request for help ends the shipment. Both nine-sign shipments stopped with a part still between the fingers. At the end of each recording, compare the head camera with the right-hand close-up."),
 ("tag-placement","Where to put 13 rack signs","nov29-13-tag-full-rack/redistributed",("D08 layout","Rack-wide layout"),"Both layouts use seven signs at the source and six at the destination. We used nine routes to choose positions for the second layout. The six orders below were held out when choosing the positions."),
 ("pillar-cells","B-pillar pickups at different shelf heights","nov29-pillar-surface-coverage",("Raised + face markers","Face markers only"),"Five B-pillars start in different cells. Each pair uses one head color camera and the same 13 rack signs. The second setup removes the three raised markers on each part."),
 ("sign-swap","Moving one of eight rack signs","nov29-face-sign-swap",("Original eight","Repositioned eight"),"One sign moves to a different position on the destination rack. Both runs keep the same eight-sign budget, head camera and pickup-face dots."),
 ("nine-signs","Keeping both destination signs","nov29-face-sign-swap/nine",("Original eight","Nine rack signs"),"The nine-sign layout keeps the original eight and adds one destination sign. Three B-pillar orders test whether the extra sign helps the robot carry and seat the part."),
 ("hatch-clearance","Lifting the hatch trim clear of the bottom shelf","nov29-13-tag-full-rack/hatch-withdrawal/lower-shelf-test",("Original withdrawal","10 mm higher"),"On the same lower-shelf hatch pickup, the second controller raises the right hand by an extra 10 mm while pulling out. Each setup runs the earlier starting pose and a fresh pose with unchanged sensors, signs and rack geometry."),
 ("hatch-pinch","Holding the hatch trim during withdrawal","nov29-hatch-preload",("Original grip","Extra finger preload"),"Both setups use the G1’s right hand and the same head camera. The new controller uses finger-joint measurements to maintain the pinch while the robot draws the hatch trim out of the rack."),
 ("depth-all","Head camera with and without depth · All 15 cells","nov29-head-rgb-49/all-cells",("Color + depth","Color only"),"We gave the G1 15 separate rack orders. Each order used the same starting pose and requested cells in both camera modes. It used one head camera, an IMU, encoders and 49 fixed tags in both setups. Each row compares one order."),
 ("floor","Removing the four floor tags","nov29-head-rgb-min-tags",("49 fixed tags","45 fixed tags"),"One head camera supplied color only. Both racks used painted part features. Two B-pillar starts were selected after earlier successes. The other cases include a new start, a door and a hatch."),
 ("sparse","Using 13 rack tags","nov29-head-rgb-min-tags/route-subset",("45 fixed tags","13 rack tags"),"The 13 markers were chosen from two earlier B-pillar runs. Neither layout has printed tags on the parts or floor. These D08 results apply to one route."),
 ("surface","Removing the raised markers from the parts","nov29-surface-cues",("Raised + face markers","Face markers only"),"Both setups have 13 rack tags and one head color camera. The second removes three raised colored markers from each workpiece. Four small dots remain on the pickup face, along with the original side paint."),
 ("surface-orders","Full orders without raised part markers","nov29-surface-cues/shipments",("Raised + face markers","Face markers only"),"Each shipment starts with 15 parts in the source rack. The robot keeps its position and inventory between transfers. An operator request ends the order."),
 ("center","Hand clearance at D08","nov29-d08-insertion",("Original approach","Adjust sideways"),"The G1 estimates the gap between its right hand and the divider. When the gap gets small, it pauses the push and shifts sideways. The rack and all 13 tags are the same."),
 ("level","Entering the hatch slot","nov29-hatch-entry",("Original reach","Level hand"),"Each 15-part shipment starts with the B-pillar, then the hatch. The new approach levels the wrist and partly folds the fingers to fit through the slot. Both runs use a head RGB-D camera and 94 tags."),
 ("closure","Closing the hand on the hatch","nov29-hatch-entry/closure",("Level hand","Aligned closure"),"The G1 uses the last head-camera observation and the positions of its finger joints to line up the grip. Each run is a continuous 15-part order on the original rack."),
 ("thumb","Moving the thumb before closing","nov29-hatch-entry/thumb",("Aligned closure","Move thumb first"),"On the same two 15-part shipments the G1 now moves the thumb independently, using the head camera and its finger-joint encoders to approach the hatch pickup point."),
 ("hatch-seat","Checking the shelf before releasing the hatch trim","nov29-hatch-entry/thumb/integrated",("Original release","Check shelf support"),"On this 15-part order the G1 picks the B-pillar first, then the hatch trim. The new code checks for shelf support before it opens the hand and uses depth from the same head camera to check where the trim settled."),
 ("eight","Using eight rack tags","nov29-one-tag-coverage",("13 rack tags","8 rack tags"),"Three tags sit on the source rack and five sit on the destination rack. Both setups use the same G1 head color camera. The rack dimensions and painted part features stay the same."),
 ("eight-face","Eight rack tags with face dots only","nov29-one-tag-coverage/face-only",("13 rack tags","8 rack tags"),"The B-pillar carries four small pickup-face dots and side paint. Both setups remove the raised colored markers. Only the number of rack tags changes."),
 ("zero","Removing the last rack tags","nov29-one-tag-coverage",("13 rack tags","0 rack tags"),"These two D08 starts test whether the current robot can locate itself after the fixed tags are removed from both racks and the robot’s map."),
 ("door","Withdrawing the door trim","nov29-door-withdrawal",("Prior reach","Straight withdrawal"),"The robot backs away from the rack while holding the trim. Two head-camera images must show the back edge of the part clear of the shelf before the turn."),
 ("turn","Making room to turn","nov29-door-withdrawal/swept-turn",("Straight withdrawal","Turn in the aisle"),"The candidate backs farther away so the long trim has room to swing as the G1 turns. Both controllers use the same head camera, encoders and IMU."),
 ("stall","Recognizing a blocked approach","nov29-entry-progress",("Original controller","Progress check"),"The new check asks for help if the robot commands forward motion and the head-camera position estimate shows almost no advance. Elapsed time includes failures."),
 ("stacked-holdout","Stacked candidate on 30 fresh single transfers","nov29-stacked-holdout/station-shim",("Original system","Stacked candidate"),"Thirty fresh-seed single transfers per arm across all 15 cells, with head RGB and 49 signs. The original system uses the pilot rack with inserts in D07–D09. The candidate adds a waist and arm reach solver, torso gaze, lower top-row entry and receiving inserts in all 15 pockets, so this is not a single-factor comparison. The original system seated 1 of 30 with 11 drops; the candidate seated 5 of 30 (5 unaided) with 14 drops. The difference is not statistically reliable."),
 ("stacked-orders","Stacked candidate on three 15-part orders","nov29-stacked-shipments/station-shim",("Original system","Stacked candidate"),"Three continuous 15-part orders per arm, with head RGB and 49 signs. The candidate also has receiving inserts in all 15 pockets, so this is not a single-factor comparison. No order got past its second part. Each arm seated 2 of the 45 requested parts (4 attempted).")
]
read=lambda p:json.loads(p.read_text())
views={'wide','source','destination','head','policy-head','eye','grip','robot'}
start_labels={
    "previous successful":"Earlier successful start",
    "cross-family stress":"Other part type",
    "fresh":"New start",
    "outcome known, images excluded from selection":"Previously tested start",
    "new prospective seed, both layouts":"New start",
    "previous failure, development":"Earlier failed start",
    "previous success, regression":"Earlier successful start",
    "untested when protocol frozen":"New start",
}
film_cache={}
def proof(name):
    if name in film_cache:return film_cache[name]
    f=runs/name
    try:
        s=read(f/"onboard-score.json")
        replay=read(f/"sensor-replay.json")
        film=read(f/"recordings-final/film-views.json")
        head=read(f/"policy-head.json")
    except FileNotFoundError:return None
    p=s["provenance"]
    assert replay["passed"] and replay["robot_bus_sha256"]==p["robot_bus_sha256"] and replay["max_command_delta"]==0
    assert set(film["views"])|{"policy-head"}==views and film["trajectory_sha256"]==p["trajectory_sha256"]==head["trajectory_sha256"]
    options=list(archive.glob("**/"+name+"-views.json"))+list(archive.glob("**/"+name+"-playback.json"))
    for path in options:
        check=read(path)
        cameras=check.get("views",{})
        if set(cameras)==views and check.get("trajectory_sha256")==film["trajectory_sha256"]:
            assert all(c["http"]==206 and c["near_end_frame_decoded"] and abs(c["duration_s"]-s["sim_seconds"])<.17
                       and c["sha256"]==(head if k=="policy-head" else film["views"][k])["sha256"] for k,c in cameras.items())
            arm={k:s[k] for k in ("run_id","kind","cohort","profile","seed","requested","attempted","completed_without_help","drops","operator_interventions","sim_seconds","stop","training_episodes","hardware","by_order")}
            arm["initial_pose"]=s["initial_pose"]
            arm["recording_receipt"]=str(path.relative_to(archive))
            arm["view_count"]=len(cameras)
            arm["sensor_exposures"]=replay["checked_exposures"]
            assert arm["completed_without_help"]==sum(r["accepted"] and not r["operator_intervention"] for r in s["by_order"])
            film_cache[name]=arm
            return arm
    return None
def entries(require_all):
    content=[]
    for key,title,dirname,labels,description in groups:
        spec=read(archive/dirname/"protocol.json")
        control=spec.get("control",spec.get("baseline"))
        profile=spec.get("profile","head-rgb" if key in {"sparse","eight","zero"} else "head-rgbd")
        if "original_profile" in spec:
            setups=[(spec["cohort"],spec[p]) for p in ("original_profile","candidate_profile")]
        else:
            candidate_field={"eight":"reduced","zero":"zero"}.get(key,"candidate")
            setups=[(control,profile),(spec[candidate_field],profile)]
        cases=spec["cases"] if isinstance(spec.get("cases"),list) else [{"seed":seed} for seed in spec["seeds"]]
        if key=="surface":
            cases=cases+read(archive/dirname/"prospective.json")["cases"]
        rows=[]
        for c in cases:
            src=c.get("source",spec.get("source",8 if key=="sparse" else None))
            seed=c["seed"]
            suffix=f"s{src:02d}" if src else "shipment"
            armnames=[f"{cohort}-{seed}-{mode}-{suffix}" for cohort,mode in setups]
            arms=[proof(n) for n in armnames]
            if any(a is None for a in arms):
                if require_all:raise RuntimeError("Awaiting both scored and verified recordings for "+repr(armnames))
                continue
            assert arms[0]["initial_pose"]==arms[1]["initial_pose"] and arms[0]["requested"]==arms[1]["requested"]
            if src: assert arms[0]["by_order"][0]["source"]==arms[1]["by_order"][0]["source"]==src
            rows.append(dict(seed=seed,source=src,selection=c.get("selection",c.get("role")),arms=arms))
        if rows:content.append(dict(id=key,title=title,labels=labels,description=description,planned_starts=len(cases),rows=rows))
    return content

def make_html(data):
    options=[]
    sections=[]
    for g in data:
        options.append(f'<option value="{g["id"]}">{escape(g["title"])}</option>')
        rows=[]
        stats=[]
        delivery_rates=[]
        cycles=[]
        for a,label in enumerate(g["labels"]):
            runs_=[r["arms"][a] for r in g["rows"]]
            n=sum(s["attempted"] for s in runs_)
            elapsed=sum(s["sim_seconds"] for s in runs_)
            placed=sum(s["completed_without_help"] for s in runs_)
            delivery_rates.append(f'{label} delivered {60*placed/elapsed:.2f}' if elapsed else f'{label} had no elapsed run time')
            orders=[o for run in runs_ for o in run["by_order"]]
            clean=[o["cycle_seconds"] for o in orders if o["accepted"] and not o["operator_intervention"]]
            cycles.append(f"{label} {median(clean):.1f} s ({len(clean)} placed)" if clean else f"{label} had no unaided placements")
            if any(run["requested"]>1 for run in runs_):
                full=sum(run["completed_without_help"]==run["requested"] for run in runs_)
                pending=sum(run["requested"]-run["attempted"] for run in runs_)
                cycles[-1]+=f". Completed {full}/{len(runs_)} shipments. {pending} parts went unattempted"
            stats.append(f'<tr><th scope="row">{escape(label)}</th>'+''.join(f'<td>{sum(s[k] for s in runs_)}/{n}</td>' for k in ("completed_without_help","drops","operator_interventions"))+"</tr>")
        for r in g["rows"]:
            s0=r["arms"][0]
            if r["source"]:
                o=s0["by_order"][0]
                label=f'S{o["source"]:02d} → D{o["destination"]:02d}'
            else:label="15-part order"
            cells=[]
            for a in r["arms"]:
                url="/history?"+urlencode({"run":a["run_id"],"camera":"policy-head"})
                row=a["by_order"][0]
                if a["requested"]>1:
                    caption=f'{a["completed_without_help"]} of {a["requested"]} placed · {a["attempted"]} attempted'
                elif a["completed_without_help"]:
                    caption="Placed"
                elif row["accepted"] and row["operator_intervention"]:
                    caption="Seated, needed confirmation"
                else:
                    caption="Dropped" if a["drops"] else "Needed help"
                cells.append(f'<td><a href="{escape(url)}">{escape(caption)} · {a["sim_seconds"]:.1f} s</a></td>')
            scope=start_labels.get(r["selection"])
            context=f'<small>{escape(scope)}</small>' if scope else ''
            rows.append(f'<tr><th scope="row">{label}{context}<small>Start {r["seed"]}</small></th>'+''.join(cells)+'</tr>')
        headings=''.join('<th scope="col">'+escape(x)+'</th>' for x in g["labels"])
        arms=[a for r in g["rows"] for a in r["arms"]]
        assert all(sum(a["training_episodes"].values())==0 and "14900K" in a["hardware"]["inference_device"] and "5090" in a["hardware"]["physics_device"] for a in arms)
        p95=[a["hardware"]["policy_update_ms"]["p95"] for a in arms]
        hw=f'New training episodes for this task: 0 from human video, 0 from teleoperation and 0 from simulation. Policy and vision ran on the i9-14900K. The RTX 5090 ran physics and rendered the cameras. Across these runs the 95th-percentile policy update took {min(p95):.1f}–{max(p95):.1f} ms.'
        ready=len(g["rows"]);planned=g.get("planned_starts",ready)
        coverage=f' Both setups have eight verified camera views for {ready} of {planned} starts. The table covers those {ready}.' if ready<planned else ''
        sections.append(f'<section data-rack-test="{g["id"]}"'+(' hidden' if sections else '')+'>'+
            '<p>'+escape(g["description"]+coverage)+'</p><table aria-label="Outcomes per attempted part"><thead><tr><th scope="col">Setup</th><th scope="col">Placed unaided</th><th scope="col">Dropped</th><th scope="col">Needed help</th></tr></thead><tbody>'+
            ''.join(stats)+'</tbody></table><p>'+escape(' and '.join(delivery_rates)+' parts per simulated minute. This includes retries and time spent on failed attempts. Operator recovery time is unmeasured. Median unaided cycle time: '+' · '.join(cycles)+'.')+'</p><h3>Recordings</h3><p>Choose a camera and select a result. Each recording runs from the start of the order through placement or the stop.</p>'+
            '<table class="tag-orders" aria-label="Matched recordings"><thead><tr><th scope="col">Order</th>'+headings+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table><p>'+escape(hw)+'</p></section>')
    return ('<!-- physical rack tests --><dialog id="rack-tests" aria-labelledby="rack-tests-title"><div class="dialog-heading"><h2 id="rack-tests-title">Latest rack tests</h2><button id="close-rack-tests" type="button">Close</button></div><div class="tag-content"><div class="rack-test-controls"><label class="tag-study-choice">Test<select id="rack-test-choice">'+''.join(options)+'</select></label><label class="tag-study-choice">Recording camera<select id="rack-test-camera"></select></label></div>'+''.join(sections)+'</div></dialog><!-- end physical rack tests -->')

def publish(page,report):
    content=make_html(report)
    lock=os.open(page.parent,os.O_RDONLY)
    try:
        fcntl.flock(lock,fcntl.LOCK_EX)
        old=page.read_text()
        pattern=r'<!-- physical rack tests -->.*?<!-- end physical rack tests -->'
        if '<!-- physical rack tests -->' in old:
            assert len(re.findall(pattern,old,re.S))==1
            new=re.sub(pattern,lambda _:content,old,flags=re.S)
        else:
            anchor='<dialog id="tag-layouts"'
            link='href="#tag-layouts" aria-haspopup="dialog">Compare tag layouts</a>'
            assert old.count(anchor)==old.count(link)==1
            new=old.replace(anchor,content+'\n'+anchor).replace(link, link+' <a id="open-rack-tests" href="#rack-tests" aria-haspopup="dialog">Latest rack tests</a>')
        if new!=old:
            with tempfile.NamedTemporaryFile(mode="w",dir=page.parent,delete=False) as f:f.write(new)
            tmp=Path(f.name);tmp.chmod(page.stat().st_mode&0o777);tmp.replace(page)
    finally:os.close(lock)

if __name__=="__main__":
    cli=argparse.ArgumentParser();cli.add_argument("--collect",action="store_true");cli.add_argument("--partial",action="store_true");cli.add_argument("--page",type=Path)
    args=cli.parse_args();out=study/"station-results.json"
    if args.collect:out.write_text(json.dumps(entries(not args.partial),indent=2)+"\n")
    if args.page:publish(args.page,read(out))
