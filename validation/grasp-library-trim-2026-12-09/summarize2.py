import json,sys,collections,numpy as np
f=sys.argv[1] if len(sys.argv)>1 else 'sweep2.jsonl'
R=[json.loads(l) for l in open(f)]
def key(r): return (r['src']+('' if r['src']!='ggx' else (' side%+d'%r['side'])),r['posture'])
G=collections.defaultdict(list)
for r in R: G[key(r)].append(r)
print('%-16s %-6s %6s %8s %8s %8s %8s %8s  %s'%('source','post','trials','blk_part','reach','precise','secure','sec/reach','secure by gravity pose (0,1,2) | precise-fail stage'))
for k in sorted(G):
    rs=G[k]; reach=[r for r in rs if not r['why'].startswith('blocked') and r['why']!='no_contact']; ok=[r for r in rs if r['ok']]
    sec=[r for r in rs if r.get('secure')]
    byp=[sum(bool(r.get('secure')) for r in rs if r['pose']==p) for p in range(3)]
    fs=collections.Counter(r.get('failed_at') or r['why'] for r in reach if not r['ok'])
    print('%-16s %-6s %6d %8d %8d %8d %8d %7.0f%%  %s | %s'%(k[0],k[1],len(rs),sum(r['why']=='blocked_part' for r in rs),len(reach),len(ok),len(sec),100*len(sec)/max(len(reach),1),byp,dict(fs.most_common(4))))
ok=[r for r in R if r.get('secure') and r['com_mm'] is not None]; nok=[r for r in R if not r.get('secure') and r['com_mm'] is not None and not r['why'].startswith('blocked')]
if ok: print('grasp point to CoM (mm), successes median %.0f (n=%d) vs reachable failures median %.0f'%(np.median([r['com_mm'] for r in ok]),len(ok),np.median([r['com_mm'] for r in nok])))
gx=[r for r in R if r['src'].startswith('ggx') and not r['why'].startswith('blocked')]
if gx:
    s=np.array([r['score'] for r in gx]); o=np.array([bool(r.get('secure')) for r in gx])
    print('GraspGen-X score: successes mean %.3f, failures mean %.3f (reachable trials)'%(s[o].mean() if o.any() else float('nan'),s[~o].mean()))
sec=[r for r in R if r.get('secure')]
if sec: print('secure grasps: settle at release median %.1f mm / %.1f deg (max %.1f mm)'%(np.median([r['settle_mm'] for r in sec]),np.median([r['settle_deg'] for r in sec]),max(r['settle_mm'] for r in sec)))
