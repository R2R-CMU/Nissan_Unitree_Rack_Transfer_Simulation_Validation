"""Identify a one-sign substitution from archived phone-free head images during carry."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import cv2
from PIL import Image
import numpy as np

study=Path(__file__).resolve().parent
runs=Path.home()/".local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard"
design=json.loads((study.parent/"nov29-one-tag-coverage/reduced-layout.json").read_text())
kept=set(design["kept_ids"]); missing=set(design["installed_ids"])-kept
detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))


def frames(cohort,seed):
    folder=runs/f"{cohort}-{seed}-head-rgb-s08"
    ex=json.loads((folder/"sensors/exposures.json").read_text())
    score=json.loads((folder/"onboard-score.json").read_text())
    events=[(e["t"],e["phase"]) for e in score["provenance"]["vision"]["events"] if "phase" in e]
    bus_hash=hashlib.sha256((folder/"robot-calibration.xml").read_bytes()).hexdigest()
    rows=[]
    for f in ex:
        rgb=np.asarray(Image.open(folder/"sensors"/f["rgb"]).convert("RGB"))
        assert hashlib.sha256(rgb.tobytes()).hexdigest()==f["rgb_sha256"]
        area_ids,dec,_=detector.detectMarkers(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY))
        areas={} if dec is None else {int(i):round(cv2.contourArea(c.astype(np.float32)),2) for i,c in zip(dec.flatten(),area_ids)}
        phase=next((p for t,p in reversed(events) if t<=f["t"]+.001),"start")
        rows.append(dict(t=f["t"],name=f["rgb"],phase=phase,rgb_sha256=f["rgb_sha256"],seen=sorted(areas),area_px2=areas))
    return {"run":folder.name,"calibration":bus_hash,"image_hw":list(rgb.shape[:2]),"fovy":ex[0]["fovy"],"rows":rows}


if __name__=="__main__":
    cases={r:frames(c,2554518947) for r,c in (("control","stock-surface-cues-bn"),("failed","stock-face-eight-bp"))}
    (study/"raw-pixels.json").write_text(json.dumps(cases,indent=2)+"\n")
    for group,d in cases.items():
        print(group,d["image_hw"],d["fovy"])
        for sec in range(14,27):
            counts=Counter(k for r in d["rows"] if sec<=r["t"]<sec+1 for k in r["seen"])
            print(sec,dict(counts))
