"""Freeze the case list and run release replays with no changes to the archived motor stream."""
import concurrent.futures
import json
import os
from pathlib import Path
import re
import subprocess
from xml.etree import ElementTree as ET
import numpy as np

study=Path(__file__).resolve().parent
holdout=study.parents[2]
deploy=Path.home()/".local/share/reel-to-real"
runs=deploy/"latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"

def read(p):return json.loads(p.read_text())
def physical_tag_ids(path):
    doc=ET.parse(path)
    tex={t.get("name"):Path(t.get("file")).name for t in doc.findall(".//texture") if t.get("file")}
    mats={m.get("name"):tex[m.get("texture")] for m in doc.findall(".//material") if m.get("texture") in tex}
    return {int(a.group(1)) for g in doc.iter("geom") if (a:=re.fullmatch(r"dock_tag_(\d+)\.png",mats.get(g.get("material"),"")))}

def register():
    ids={}
    def add(cohort,c,profile,arm):
        n=f"{cohort}-{c['seed']}-{profile}-s{c['source']:02d}"
        ids.setdefault(n,set()).add(arm)
    for name in ["nov29-all-cell-tag-comparison","nov29-no-part-tags/all-cells","nov29-head-rgb-49/all-cells","nov29-13-tag-full-rack","nov29-13-tag-full-rack/redistributed","nov29-pillar-surface-coverage"]:
        p=read(holdout/name/"protocol.json")
        cases=p.get("orders",p.get("cases"))
        if "baseline" in p:arms=[(p["baseline"],p["profile"]),(p["cohort"],p["profile"])]
        elif "candidate_profile" in p:arms=[(p["cohort"],p["original_profile"]),(p["cohort"],p["candidate_profile"])]
        else:arms=[(p["control"],p["profile"]),(p["candidate"],p["profile"])]
        for c in cases:
            for cohort,profile in arms:add(cohort,c,profile,name)
    for p in sorted(runs.glob("*-s08/onboard-score.json")):
        s=read(p)
        if s["kind"]!="lane" or s["by_order"][0]["destination"]!=8 or s["profile"]!="head-rgb":continue
        fixed=physical_tag_ids(p.parent/"scene.xml")
        if len(fixed) in (8,9,13) and not any(i in (30,118,119,120,121) or i>=400 for i in fixed):
            ids.setdefault(p.parent.name,set()).add("D08 eight/nine/thirteen head-RGB signs")
    result={n:sorted(tags) for n,tags in sorted(ids.items())}
    (study/"cases.json").write_text(json.dumps(result,indent=2)+"\n")
    return result

def run(name):
    f=runs/name; out=study/"decisions"/(name+".json")
    if out.exists():return
    bus=np.load(f/"robot-bus.npz",allow_pickle=False)
    phase=[v.decode() if isinstance(v,bytes) else str(v) for v in bus["phase"]]
    if "verify_placement" not in phase and "withdraw" not in phase:
        assert (f/"sensor-replay.json").exists() and read(f/"sensor-replay.json")["passed"]
        out.write_text(json.dumps(dict(run=name,applicable=False,reason="Never withdrew or entered placement verification",first=None,phase=sorted(set(phase))))+"\n");return
    s=read(f/"onboard-score.json")
    tree=deploy/("onboard-frozen-"+s["cohort"])
    if not (tree/"venv/bin/python").exists():
        out.write_text(json.dumps(dict(run=name,applicable=True,missing="Archived controller checkout unavailable"))+"\n");return
    env=dict(os.environ,PYTHONPATH=str(tree),MUJOCO_GL="egl",CUDA_VISIBLE_DEVICES="",OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
    job=subprocess.run([str(tree/"venv/bin/python"),"-u",str(study/"observe.py"),str(f),str(out)],cwd=tree,env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    if job.returncode:
        (study/"decisions"/(name+".log")).write_text(job.stdout)
        raise RuntimeError(name+" "+job.stdout[-600:])
    print(name,out.stat().st_size,flush=True)

if __name__=="__main__":
    (study/"decisions").mkdir(exist_ok=True)
    ids=register()
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(run,ids))
