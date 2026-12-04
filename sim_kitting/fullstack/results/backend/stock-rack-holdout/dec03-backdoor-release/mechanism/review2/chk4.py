import json,glob,collections,numpy as np,os
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
for f in sorted(glob.glob(S+'lowcmd/*.cmd.json')):
    D=json.load(open(f)); run=D['run']; L=D['log']
    kind='lane' if 'bdpilot' in run else 'order'
    sf=S+('lanes/' if kind=='lane' else 'stall/')+run+'.json'
    SL=json.load(open(sf))['log']; sc=json.load(open(R+run+'/onboard-score.json'))
    # contiguous lower/open blocks
    blocks=[];cur=None
    for e in L:
        if e['phase'] in('lower','open'):
            if cur is None: cur=[e['t'],e['t']]
            cur[1]=e['t']
        elif cur is not None: blocks.append(cur);cur=None
    for b in blocks:
        ords={x['order'] for x in SL if b[0]-1e-6<=x['t']<=b[1]+1e-6}
        info=[(n,sc['by_order'][n]['destination'],sc['by_order'][n]['accepted'],sc['by_order'][n]['family'][:9]) for n in ords]
        if any(i[1] in (1,3) and not i[2] for i in info): print(run[-38:-20],kind,'block %.2f-%.2f'%tuple(b),info)
