import json,collections,numpy as np
R=[json.loads(l) for l in open('stage3.jsonl')]
key=lambda r:r['src']+'/'+r['posture']
print('A. nominal, no table, gravity 0: secure, squeezed (thumb>=2 N and fingers>=2 N at end of shake), settle')
for k in sorted({key(r) for r in R}):
    A=[r for r in R if r['arm']=='A' and key(r)==k]
    sec=[r for r in A if r.get('secure')]
    sq=[r for r in sec if r['end_force_N']['thumb']>=2 and r['end_force_N']['fingers']>=2]
    sq5=[r for r in sq if r['settle_mm']<=5]
    print('  %-14s grasps %3d secure %3d squeezed %3d  (+ settle<=5 mm: %3d) | settle mm median %.1f p90 %.1f'%(k,len(A),len(sec),len(sq),len(sq5),
          np.median([r['settle_mm'] for r in sec]) if sec else np.nan,np.percentile([r['settle_mm'] for r in sec],90) if sec else np.nan))
print('B. on a table, per resting pose (p=0.53/0.25/0.22): blocked_table / reachable / secure / squeezed')
for k in sorted({key(r) for r in R}):
    row=[]
    for p in range(3):
        B=[r for r in R if r['arm']=='B' and key(r)==k and r['pose']==p]
        reach=[r for r in B if not r['why'].startswith('blocked') and r['why']!='no_contact']
        sec=[r for r in B if r.get('secure')]; sq=[r for r in sec if r['end_force_N']['thumb']>=2 and r['end_force_N']['fingers']>=2]
        row.append('%d/%d/%d/%d'%(sum(r['why']=='blocked_table' for r in B),len(reach),len(sec),len(sq)))
    print('  %-14s'%k,'  '.join(row))
print('C. pinch, position error with a 50 mm preshape (secure / trials, and blocked)')
for k in sorted({key(r) for r in R if r['arm']=='C'}):
    for mag in (.01,.02):
        C=[r for r in R if r['arm']=='C' and key(r)==k and abs(max(map(abs,r['dpos']))-mag)<1e-6]
        print('  %-14s %2d mm: secure %3d/%3d blocked %3d'%(k,mag*1000,sum(bool(r.get('secure')) for r in C),len(C),sum(r['why'].startswith('blocked') for r in C)))
