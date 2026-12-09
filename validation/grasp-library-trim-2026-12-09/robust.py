"""Robustness of the library grasps (secure under all three gravity directions in sweep 2): wrist pose errors about
the grasp point (10 / 20 mm along +-x, +-y, +-z; 3 / 6 deg about +-x, +-y, +-z), and the nominal pose with mass
0.45 kg or pad friction 0.7. Gravity pose 0, no table. Writes robust.jsonl."""
import json,collections,numpy as np,multiprocessing as mp
import candidates as C,validate as V
FOLDER='trim_s1.00'
def init():
    global CANDS,S,LABS
    v=C.load(FOLDER); S=C.stable_poses(v)
    CANDS={'own':C.own(v,n_points=200,angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_all.npz',v),'ggxpalm':C.ggx_palm('ggx/trim_g1_all.npz')}
    LABS={'nominal':V.Lab(FOLDER,table=False),'mass0.45':V.Lab(FOLDER,table=False,mass=.45),'pad0.7':V.Lab(FOLDER,table=False,pad_friction=.7)}
def work(a):
    src,i,post,kind,dp,dr=a; c=CANDS[src][i]; w=bool(c.get('wrist'))
    lab=LABS[kind if kind in LABS else 'nominal']
    r=V.trial(lab,S[0][0],c['T'],dpos=np.array(dp),drot=np.array(dr),posture=post,wrist=w,open_approach=w)
    return dict(src=src,i=i,posture=post,kind=kind,dpos=dp,drot=dr,**r)
if __name__=='__main__':
    R=[json.loads(l) for l in open('sweep2.jsonl')]
    cnt=collections.Counter((r['src'],r['i'],r['posture']) for r in R if r.get('secure'))
    lib=[k for k,v in cnt.items() if v==3]
    E=np.eye(3); jobs=[]
    for src,i,post in lib:
        jobs.append((src,i,post,'nominal',[0,0,0],[0,0,0]))
        jobs+= [(src,i,post,'mass0.45',[0,0,0],[0,0,0]),(src,i,post,'pad0.7',[0,0,0],[0,0,0])]
        for mag in (.01,.02):
            for ax in range(3):
                for s in (1,-1): jobs.append((src,i,post,'pos%dmm'%(mag*1000),list(s*mag*E[ax]),[0,0,0]))
        for deg in (3,6):
            for ax in range(3):
                for s in (1,-1): jobs.append((src,i,post,'rot%ddeg'%deg,[0,0,0],list(s*np.radians(deg)*E[ax])))
    print(len(lib),'library grasps',len(jobs),'trials',flush=True)
    init()
    with mp.Pool(6,initializer=init) as pool, open('robust.jsonl','w') as f:
        for r in pool.imap_unordered(work,jobs,chunksize=10): f.write(json.dumps(r,default=float)+'\n'); f.flush()
    print('done',flush=True)
