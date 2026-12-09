"""No-table membership sweep: own sampler vs GraspGen-X proposals, pinch vs the pipeline's wrap posture, three
gravity directions (the scanned part's three most likely resting orientations). Writes sweep1.jsonl."""
import json,sys,collections,numpy as np,multiprocessing as mp
import candidates as C,validate as V
FOLDER='trim_s1.00'
def work(args):
    src,i,pose_i,posture=args
    v=C.load(FOLDER); S=C.stable_poses(v)
    global LAB,CANDS
    c=CANDS[src][i]; r=V.trial(LAB,S[pose_i][0],c['T'],posture=posture)
    return dict(src=src,i=i,pose=pose_i,posture=posture,com_mm=round(1000*float(np.linalg.norm(c['T'][:3,3]-CM)),1),**{k:v for k,v in r.items()})
def init():
    global LAB,CANDS,CM
    v=C.load(FOLDER); CM=v.center_mass; LAB=V.Lab(FOLDER,table=False)
    CANDS={'own':C.own(v,n_points=int(sys.argv[1]),angles=12,seed=0),'ggx':C.ggx('ggx/trim_g1_s1.npz')}
if __name__=='__main__':
    init(); jobs=[(s,i,p,q) for s in ('own','ggx') for i in range(len(CANDS[s])) for p in range(3) for q in ('pinch','wrap')]
    print(len(jobs),'trials',flush=True)
    with mp.Pool(6,initializer=init) as pool, open('sweep1.jsonl','w') as f:
        for r in pool.imap_unordered(work,jobs,chunksize=20):
            f.write(json.dumps(r,default=float)+'\n')
    rows=[json.loads(l) for l in open('sweep1.jsonl')]
    for s in ('own','ggx'):
        for q in ('pinch','wrap'):
            R=[r for r in rows if r['src']==s and r['posture']==q]; c=collections.Counter(r['why'] for r in R)
            ok=[r for r in R if r['ok']]; tested=[r for r in R if not r['why'].startswith('blocked')]
            print(s,q,len(R),dict(c),'ok/reachable %d/%d'%(len(ok),len(tested)),'ok com_mm median',np.median([r['com_mm'] for r in ok]) if ok else '-')
