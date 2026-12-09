"""Final run (validate v3: after two reviews). Stage F: no support; stage T: on a table in each resting pose;
stage R: robustness of the table-secure grasps (on the table, same resting pose): wrist error 10/20 mm along +-x,y,z
about the grasp point, 3/6 deg about +-x,y,z, mass 0.45 kg, pad friction 0.7. Sources: own (pinch), ggx snapped
(pinch, both thumb sides), ggxpalm (pinch and the pipeline's wrap). Writes final_F.jsonl, final_T.jsonl, final_R.jsonl."""
import json,sys,collections,numpy as np,multiprocessing as mp
import candidates as C,validate as V
FOLDER='trim_s1.00'
def init():
    global CANDS,S,CM,LABS
    v=C.load(FOLDER); CM=v.center_mass; S=C.stable_poses(v)
    CANDS={'own':C.own(v,n_points=200,angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_all.npz',v),'ggxpalm':C.ggx_palm('ggx/trim_g1_all.npz')}
    LABS={'F':V.Lab(FOLDER,table=False),'T':V.Lab(FOLDER,table=True),'mass0.45':V.Lab(FOLDER,table=True,mass=.45),'pad0.7':V.Lab(FOLDER,table=True,pad_friction=.7)}
def work(a):
    stage,kind,src,i,pose,post,dp,dr=a; c=CANDS[src][i]; w=bool(c.get('wrist'))
    lab=LABS[stage] if stage in ('F','T') else LABS.get(kind,LABS['T'])
    r=V.trial(lab,S[pose][0],c['T'],dpos=np.array(dp),drot=np.array(dr),posture=post,wrist=w,open_approach=w)
    return dict(stage=stage,kind=kind,src=src,i=i,side=c.get('side'),point=c.get('point'),score=c.get('score'),pose=pose,posture=post,
                dpos=dp,drot=dr,com_mm=round(1000*float(np.linalg.norm(c['T'][:3,3]-CM)),1) if not w else None,**r)
def go(jobs,fn):
    with mp.Pool(6,initializer=init) as pool, open(fn,'w') as f:
        for r in pool.imap_unordered(work,jobs,chunksize=10): f.write(json.dumps(r,default=float)+'\n'); f.flush()
if __name__=='__main__':
    init(); z=[0,0,0]
    base=[(s,i,p,q) for s in CANDS for i in range(len(CANDS[s])) for p in range(3) for q in (('pinch','wrap') if s=='ggxpalm' else ('pinch',))]
    if 'F' in sys.argv: go([('F','nominal',s,i,p,q,z,z) for s,i,p,q in base],'final_F.jsonl'); print('F done',flush=True)
    if 'T' in sys.argv: go([('T','nominal',s,i,p,q,z,z) for s,i,p,q in base],'final_T.jsonl'); print('T done',flush=True)
    if 'R' in sys.argv:
        T=[json.loads(l) for l in open('final_T.jsonl')]; lib=[(r['src'],r['i'],r['pose'],r['posture']) for r in T if r.get('secure')]
        E=np.eye(3); jobs=[]
        for s,i,p,q in lib:
            jobs+=[('R','mass0.45',s,i,p,q,z,z),('R','pad0.7',s,i,p,q,z,z)]
            for mag in (.01,.02):
                for ax in range(3):
                    for sg in (1,-1): jobs.append(('R','pos%dmm'%(mag*1000),s,i,p,q,list(sg*mag*E[ax]),z))
            for deg in (3,6):
                for ax in range(3):
                    for sg in (1,-1): jobs.append(('R','rot%ddeg'%deg,s,i,p,q,z,list(sg*np.radians(deg)*E[ax])))
        print(len(lib),'table-secure grasps',len(jobs),'robustness trials',flush=True)
        go(jobs,'final_R.jsonl'); print('R done',flush=True)
