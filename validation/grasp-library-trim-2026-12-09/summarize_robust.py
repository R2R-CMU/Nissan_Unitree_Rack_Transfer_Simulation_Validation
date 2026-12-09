import json,collections,numpy as np
R=[json.loads(l) for l in open('robust.jsonl')]
kinds=['nominal','mass0.45','pad0.7','pos10mm','pos20mm','rot3deg','rot6deg']
srcs=sorted({(r['src'],r['posture']) for r in R})
print('%-18s'%'source/posture'+''.join('%10s'%k for k in kinds)+'   grasps secure in ALL perturbations')
for s,p in srcs:
    row=[];G=collections.defaultdict(list)
    for r in R:
        if (r['src'],r['posture'])==(s,p): G[r['i']].append(r)
    for k in kinds:
        rs=[r for r in R if (r['src'],r['posture'])==(s,p) and r['kind']==k]
        row.append('%5.0f%%'%(100*np.mean([bool(r.get('secure')) for r in rs])) if rs else '-')
    allok=sum(all(bool(r.get('secure')) for r in v) for v in G.values())
    ok10=sum(all(bool(r.get('secure')) for r in v if r['kind'] in ('nominal','pos10mm','rot3deg')) for v in G.values())
    print('%-18s'%(s+'/'+p)+''.join('%10s'%x for x in row)+'   all: %d/%d   nominal+10mm+3deg: %d/%d'%(allok,len(G),ok10,len(G)))
