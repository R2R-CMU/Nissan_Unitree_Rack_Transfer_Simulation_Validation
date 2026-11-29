"""Build the team station's matched-trial tables from scored, fully recorded work orders."""
import argparse
import fcntl
import hashlib
from html import escape
import json
import os
from pathlib import Path
import re
import tempfile
from urllib.parse import urlencode

study=Path(__file__).resolve().parent
archive=study.parent
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
groups=[
 ("floor","Removing the four floor tags","nov29-head-rgb-min-tags",("49 fixed tags","45 fixed tags"),"One head camera supplied color only. Both racks used painted part features. Two B-pillar starts were selected after earlier successes. The other cases include a new start, a door and a hatch."),
 ("sparse","Using 13 rack tags","nov29-head-rgb-min-tags/route-subset",("45 fixed tags","13 rack tags"),"The 13 markers were chosen from two earlier B-pillar runs. Neither layout has printed tags on the parts or floor. These D08 results apply to one route."),
 ("level","Entering the hatch slot","nov29-hatch-entry",("Original reach","Level hand"),"Each 15-part shipment starts with the B-pillar, then the hatch. The new approach levels the wrist and partly folds the fingers to fit through the slot. Both runs use a head RGB-D camera and 94 tags."),
 ("closure","Closing the hand on the hatch","nov29-hatch-entry/closure",("Level hand","Aligned closure"),"The G1 uses the last head-camera observation and the positions of its finger joints to line up the grip. Each run is a continuous 15-part order on the original rack."),
 ("door","Withdrawing the door trim","nov29-door-withdrawal",("Prior reach","Straight withdrawal"),"The robot backs away from the rack while holding the trim. Two head-camera images must show the back edge of the part clear of the shelf before the turn."),
 ("turn","Making room to turn","nov29-door-withdrawal/swept-turn",("Straight withdrawal","Turn in the aisle"),"The candidate backs farther away so the long trim has room to swing as the G1 turns. Both controllers use the same head camera, encoders and IMU."),
 ("stall","Recognizing a blocked approach","nov29-entry-progress",("Original controller","Progress check"),"The new check asks for help if the robot commands forward motion and the head-camera position estimate shows almost no advance. Elapsed time includes failures.")
]
read=lambda p:json.loads(p.read_text())
views={'wide','source','destination','head','policy-head','eye','grip','robot'}
start_labels={
    "previous successful":"Earlier successful start",
    "cross-family stress":"Other part type",
    "fresh":"New start",
    "outcome known, images excluded from selection":"Previously tested start",
    "new prospective seed, both layouts":"New start",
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
        profile=spec.get("profile","head-rgb" if key=="sparse" else "head-rgbd")
        cases=spec["cases"] if "cases" in spec else [{"seed":seed} for seed in spec["seeds"]]
        rows=[]
        for c in cases:
            src=c.get("source",8 if key=="sparse" else None)
            seed=c["seed"]
            suffix=f"s{src:02d}" if src else "shipment"
            armnames=[f"{cohort}-{seed}-{profile}-{suffix}" for cohort in (control,spec["candidate"])]
            arms=[proof(n) for n in armnames]
            if any(a is None for a in arms):
                if require_all:raise RuntimeError("Awaiting both scored and verified recordings for "+repr(armnames))
                continue
            assert arms[0]["initial_pose"]==arms[1]["initial_pose"] and arms[0]["requested"]==arms[1]["requested"]
            if src: assert arms[0]["by_order"][0]["source"]==arms[1]["by_order"][0]["source"]==src
            rows.append(dict(seed=seed,source=src,selection=c.get("selection"),arms=arms))
        if rows:content.append(dict(id=key,title=title,labels=labels,description=description,rows=rows))
    return content

def make_html(data):
    options=[]
    sections=[]
    for g in data:
        options.append(f'<option value="{g["id"]}">{escape(g["title"])}</option>')
        rows=[]
        stats=[]
        for a,label in enumerate(g["labels"]):
            runs_=[r["arms"][a] for r in g["rows"]]
            n=sum(s["attempted"] for s in runs_)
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
                    caption=f'{a["completed_without_help"]} of {a["attempted"]} tried placed'
                else:caption="Placed" if a["completed_without_help"] else "Dropped" if a["drops"] else "Needed help"
                cells.append(f'<td><a href="{escape(url)}">{escape(caption)} · {a["sim_seconds"]:.1f} s</a></td>')
            scope=start_labels.get(r["selection"])
            context=f'<small>{escape(scope)}</small>' if scope else ''
            rows.append(f'<tr><th scope="row">{label}{context}<small>Start {r["seed"]}</small></th>'+''.join(cells)+'</tr>')
        headings=''.join('<th scope="col">'+escape(x)+'</th>' for x in g["labels"])
        arms=[a for r in g["rows"] for a in r["arms"]]
        assert all(sum(a["training_episodes"].values())==0 and "14900K" in a["hardware"]["inference_device"] and "5090" in a["hardware"]["physics_device"] for a in arms)
        p95=[a["hardware"]["policy_update_ms"]["p95"] for a in arms]
        hw=f'No training episodes. Policy and vision ran on the i9-14900K. The RTX 5090 ran physics and rendered the cameras. Across these runs the 95th-percentile policy update took {min(p95):.1f}–{max(p95):.1f} ms.'
        sections.append(f'<section data-rack-test="{g["id"]}"'+(' hidden' if sections else '')+'>'+
            '<p>'+escape(g["description"])+'</p><table aria-label="Outcomes per attempted part"><thead><tr><th scope="col">Setup</th><th scope="col">Placed unaided</th><th scope="col">Dropped</th><th scope="col">Needed help</th></tr></thead><tbody>'+
            ''.join(stats)+'</tbody></table><h3>Recordings</h3><p>Select a result to watch. Times run from start to stop. Switch cameras during playback.</p>'+
            '<table class="tag-orders" aria-label="Matched recordings"><thead><tr><th scope="col">Order</th>'+headings+'</tr></thead><tbody>'+''.join(rows)+'</tbody></table><p>'+escape(hw)+'</p></section>')
    return ('<!-- physical rack tests --><dialog id="rack-tests" aria-labelledby="rack-tests-title"><div class="dialog-heading"><h2 id="rack-tests-title">Latest rack tests</h2><button id="close-rack-tests" type="button">Close</button></div><div class="tag-content"><label class="tag-study-choice">Test<select id="rack-test-choice">'+''.join(options)+'</select></label>'+''.join(sections)+'</div></dialog><!-- end physical rack tests -->')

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
