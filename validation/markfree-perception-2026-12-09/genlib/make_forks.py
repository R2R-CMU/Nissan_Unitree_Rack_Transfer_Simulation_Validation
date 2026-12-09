"""Make one fork per screened generator entry: copy of onboard-frozen-stock-genlib-ha + settings library_override.
Pinch entries have thumb_1 (-1.24) beyond the Dex3 limit (-1.047): clamped to the limit (what the rig evaluated)."""
import json, subprocess, sys, numpy as np
D='/home/r2r/.local/share/reel-to-real'; SRC=f'{D}/onboard-frozen-stock-genlib-ha'
FAM={'pillar':'lh_upper_b_pillar','back_door':'back_door_finisher'}
PICK={'pillar':[1,3,4,12,13,15],'back_door':[2,3,9,12,13,14]}
made=[]
for f,ranks in PICK.items():
    top={t['rank']:t for t in json.load(open(f'/home/r2r/.local/share/r2r-grasp-lib/generator/out/gen_{f}.json'))['top']}
    for r in ranks:
        e=top[r]['entry']; hs=list(e['hand_shut']); clamped=hs[1]<-1.047
        hs[1]=max(hs[1],-1.047)
        name=f"{'p' if f=='pillar' else 'b'}{r}-scr"; dst=f'{D}/onboard-frozen-stock-genlib-{name}'
        subprocess.run(f"test -e {dst} || (mkdir -p {dst} && cp -a {SRC}/robot {SRC}/venv {dst}/ && rsync -a --exclude __pycache__ --exclude sim_kitting/fullstack/results {SRC}/sim_kitting {dst}/ && cp -a {SRC}/sim_kitting/fullstack/results {dst}/sim_kitting/fullstack/)",shell=True,check=True)
        p=f'{dst}/sim_kitting/fullstack/onboard-settings.json'; s=json.load(open(p))
        s['library_override']={FAM[f]:dict(pick_offset=e['pick_offset_part_m'],wrist=e['wrist_part'],hand_shut=hs,finger_gain=e['finger_gain'])}
        json.dump(s,open(p,'w'),indent=1)
        made.append(dict(fork=name,family=f,rank=r,posture=e['posture'],thumb_clamped=clamped,entry=s['library_override']))
json.dump(made,open('/home/r2r/.local/share/r2r-grasp-lib/genlib/screen_forks.json','w'),indent=1)
print(' '.join(m['fork'] for m in made))
