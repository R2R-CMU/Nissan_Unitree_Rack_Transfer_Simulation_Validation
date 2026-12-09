"""Make one fork per screened generator entry: copy of onboard-frozen-stock-genlib-ha + settings library_override.
Pinch entries have thumb_1 (-1.24) beyond the Dex3 limit (-1.047): clamped to the limit (what the rig evaluated)."""
import json, subprocess, sys, numpy as np
D='/home/r2r/.local/share/reel-to-real'; SRC=f'{D}/onboard-frozen-stock-genlib-hatch-hj'
FAM={'hatch':'upper_hatch_finisher'}
PICK={'hatch':[1,2,3,5,7,12]}
made=[]
for f,ranks in PICK.items():
    top={t['rank']:t for t in json.load(open(f'/home/r2r/.local/share/r2r-grasp-lib/generator/out/gen_{f}.json'))['top']}
    for r in ranks:
        e=top[r]['entry']; hs=list(e['hand_shut']); clamped=hs[1]<-1.047
        hs[1]=max(hs[1],-1.047)
        name=f"h{r}-scr"; dst=f'{D}/onboard-frozen-stock-genlib-{name}'
        subprocess.run(f"test -e {dst} || (mkdir -p {dst} && cp -a {SRC}/robot {SRC}/venv {dst}/ && rsync -a --exclude __pycache__ --exclude sim_kitting/fullstack/results {SRC}/sim_kitting {dst}/ && cp -a {SRC}/sim_kitting/fullstack/results {dst}/sim_kitting/fullstack/)",shell=True,check=True)
        p=f'{dst}/sim_kitting/fullstack/onboard-settings.json'; s=json.load(open(p))
        s['library_override']={FAM[f]:dict(pick_offset=e['pick_offset_part_m'],wrist=e['wrist_part'],hand_shut=hs,finger_gain=e['finger_gain'])}
        json.dump(s,open(p,'w'),indent=1)
        made.append(dict(fork=name,family=f,rank=r,posture=e['posture'],thumb_clamped=clamped,entry=s['library_override']))
json.dump(made,open('/home/r2r/.local/share/r2r-grasp-lib/genlib/screen_forks_hatch.json','w'),indent=1)
print(' '.join(m['fork'] for m in made))
