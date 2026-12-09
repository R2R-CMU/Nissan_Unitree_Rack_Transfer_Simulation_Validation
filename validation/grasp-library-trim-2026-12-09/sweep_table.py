"""Sweep T (table): same as sweep 2 but on a table (each resting pose sits on its own support); wrap only for ggxpalm (the other wrap arms were ~99% blocked). Sweep 2 (validate v2, after review + the wrist-joint fix): no-table grasp membership for three candidate sources:
own wall-pinch sampler; GraspGen-X `unitree_g1` proposals mapped semantically (pinch point snapped to the wall,
each thumb side separately); GraspGen-X mapped by palm alignment. Postures: pinch, and the pipeline's wrap.
Gravity: the scanned part's three most likely resting orientations. mass 0.3 kg, pad friction 1.0, links 0.5,
part 0.7. Writes sweep2.jsonl; summary by summarize2.py."""
import json,sys,numpy as np,multiprocessing as mp
import candidates as C,validate as V
FOLDER='trim_s1.00'
def init():
    global LAB,CANDS,CM,S
    v=C.load(FOLDER); CM=v.center_mass; S=C.stable_poses(v); LAB=V.Lab(FOLDER,table=True)
    CANDS={'own':C.own(v,n_points=200,angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_all.npz',v),'ggxpalm':C.ggx_palm('ggx/trim_g1_all.npz')}
def work(a):
    src,i,pose,posture=a; c=CANDS[src][i]; wrist=bool(c.get('wrist'))
    r=V.trial(LAB,S[pose][0],c['T'],posture=posture,wrist=wrist,open_approach=wrist)
    return dict(src=src,i=i,side=c.get('side'),point=c.get('point'),score=c.get('score'),pose=pose,posture=posture,
                com_mm=round(1000*float(np.linalg.norm(c['T'][:3,3]-CM)),1) if not wrist else None,**r)
if __name__=='__main__':
    init()
    jobs=[(s,i,p,q) for s in CANDS for i in range(len(CANDS[s])) for p in range(3) for q in (('pinch','wrap') if s=='ggxpalm' else ('pinch',))]
    print({s:len(c) for s,c in CANDS.items()},len(jobs),'trials',flush=True)
    with mp.Pool(6,initializer=init) as pool, open('sweep_table.jsonl','w') as f:
        for r in pool.imap_unordered(work,jobs,chunksize=25):
            f.write(json.dumps(r,default=float)+'\n'); f.flush()
    print('done',flush=True)
