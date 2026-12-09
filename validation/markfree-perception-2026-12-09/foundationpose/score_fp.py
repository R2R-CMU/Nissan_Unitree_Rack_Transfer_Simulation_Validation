"""Summarise FoundationPose (fp_<mode>.json) next to the ICP baselines on the same samples (masks >= 200 px)."""
import json, sys, numpy as np, os
PB='/home/r2r/.local/share/r2r-grasp-lib/posebench'
def s(x):
    x=np.array([v for v in x if v is not None and np.isfinite(v)])
    return '%5.1f /%6.1f /%6.1f'%(np.median(x),np.percentile(x,90),x.max()) if len(x) else '  -'
PRE=os.environ.get('PRE','fp')
for mode in sys.argv[1:] or ['o','hand','placed']:
    if not os.path.exists(f'{PRE}_{mode}.json'): continue
    
    icp={}
    for name in (f'icp2_{mode}_0.json',):
        p=f'{PB}/{name}'
        if os.path.exists(p): icp={'/'.join(r['file'].split('/')[-2:]):r for r in json.load(open(p))}
    rows=json.load(open(f'{PRE}_{mode}.json'))
    keep=[r for r in rows if r.get('err_mm') is not None]
    big=[]
    for r in rows:
        k='/'.join(r['file'].split('/')[-2:])
        if k in icp: big.append((r,icp[k]))
    for cam in ('head','wrist','all'):
        R=[r for r in rows if cam=='all' or r.get('cam')==cam]
        print('%-6s FP   %-5s n %3d err %2d | mm %s | deg %s | s/sample %.2f'%(mode,cam,len(R),sum(r.get('err_mm') is None for r in R),s([r.get('err_mm') for r in R]),s([r.get('err_deg') for r in R]),
              np.median([r['runtime_s'] for r in R if r.get('runtime_s')]) if R else 0))
    if big:
        print('%-6s same samples as ICP2 (n %d): FP mm %s deg %s | ICP2 mm %s deg %s'%(mode,len(big),s([a.get('err_mm') for a,b in big]),s([a.get('err_deg') for a,b in big]),s([b.get('err_mm') for a,b in big]),s([b.get('err_deg') for a,b in big])))
