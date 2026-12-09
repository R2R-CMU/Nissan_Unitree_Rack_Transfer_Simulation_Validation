"""Stage 3 on the 102 library grasps (secure under all three gravity directions in sweep 2):
 A. nominal, no table, gravity pose 0: settle and end-of-shake normal force by side (thumb / fingers / palm),
    to separate squeezed holds from hooked ones;
 B. table=True on the three resting poses (the weld fix had not been rerun with a table);
 C. pinch arms only: the +-10 / +-20 mm position errors again with a 50 mm preshape gap (robust.py used 30 mm, which
    leaves ~13 mm per side on a 4.4 mm wall, so closing-axis errors were blocked by construction).
Writes stage3.jsonl."""
import json,collections,numpy as np,multiprocessing as mp
import candidates as C,validate as V
FOLDER='trim_s1.00'
def init():
    global CANDS,S,LT,LN
    v=C.load(FOLDER); S=C.stable_poses(v)
    CANDS={'own':C.own(v,n_points=200,angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_all.npz',v),'ggxpalm':C.ggx_palm('ggx/trim_g1_all.npz')}
    LT=V.Lab(FOLDER,table=True); LN=V.Lab(FOLDER,table=False)
def work(a):
    arm,src,i,post,pose,dp,gap=a; c=CANDS[src][i]; w=bool(c.get('wrist'))
    r=V.trial(LT if arm=='B' else LN,S[pose][0],c['T'],dpos=np.array(dp),posture=post,wrist=w,open_approach=w,preshape_gap=gap)
    return dict(arm=arm,src=src,i=i,posture=post,pose=pose,dpos=dp,gap=gap,**r)
if __name__=='__main__':
    R=[json.loads(l) for l in open('sweep2.jsonl')]
    cnt=collections.Counter((r['src'],r['i'],r['posture']) for r in R if r.get('secure'))
    lib=[k for k,v in cnt.items() if v==3]; E=np.eye(3); jobs=[]
    for src,i,post in lib:
        jobs.append(('A',src,i,post,0,[0,0,0],None))
        jobs+=[('B',src,i,post,p,[0,0,0],None) for p in range(3)]
        if post=='pinch':
            for mag in (.01,.02):
                for ax in range(3):
                    for s in (1,-1): jobs.append(('C',src,i,post,0,list(s*mag*E[ax]),.05))
    print(len(lib),'grasps',len(jobs),'trials',flush=True); init()
    with mp.Pool(6,initializer=init) as pool, open('stage3.jsonl','w') as f:
        for r in pool.imap_unordered(work,jobs,chunksize=8): f.write(json.dumps(r,default=float)+'\n'); f.flush()
    print('done',flush=True)
