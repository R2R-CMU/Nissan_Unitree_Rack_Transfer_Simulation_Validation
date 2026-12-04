"""Post hoc S01: integral trim x/y (as logged by cmdlog when applied) at the first tick of each phase after extract."""
import json,glob
for f in sorted(glob.glob('*.cmd.json')):
    L=json.load(open(f))['log']; seen={}; out=[]
    for e in L:
        if e['phase'] not in seen and e['phase'] in ('carry','orient_payload','preinsert','insert','lower'):
            seen[e['phase']]=1; out.append('%s %+.3f/%+.3f'%(e['phase'][:6],*e['trim'][:2]))
    # also trim near the end of carry when last applied
    ca=[e for e in L if e['phase']=='carry' and any(e['speed'])]
    out.append('lastcarryapplied %+.3f/%+.3f'%tuple(ca[-1]['trim'][:2]))
    print(f[6:30],' | '.join(out))
