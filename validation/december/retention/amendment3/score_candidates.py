"""Task 2 scoring (frozen v1 of the compliant closure model, advisor formulation).
Per candidate and closure variant: unilateral pads (drop any pad with Fn<0 and re-solve), torque clip check,
friction check ratio/mu with mu = 1.7 (pad friction in the scene), rank nullity for 2-pad candidates."""
import sys, json
from pathlib import Path
sys.path.insert(0, '/home/r2r/nissan-dev-scratch-amd3')
import numpy as np
import compliant_model as cm
MU = 1.7
L = json.loads(Path('/home/r2r/nissan-dec-runs/libraries/part1.json').read_text())

def score(c):
    dropped = []
    cur = c
    while True:
        res = cm.solve(cur, mode='predicted', gravity=False, wrist_R=np.eye(3))
        neg = [p for p in res['pads'] if p['Fn'] < 0]
        if not neg or len(cur['contacts']) <= 1:
            break
        dropped += [p['digit'] for p in neg]
        cur = dict(cur, contacts=[ct for ct in cur['contacts'] if ct['digit'] not in {p['digit'] for p in neg}])
    clipped = {jn: round(float(v), 4) for jn, v in res['tau_pred'].items()}
    _, _, _, kp, lim = cm.touch_and_overtravel(cur)
    clip = [jn for jn in res['tau_pred'] if abs(res['tau_pred'][jn]) > lim[jn]]
    ratios = [p['ratio'] for p in res['pads']]
    return dict(id=c['id'], digits_used=[p['digit'] for p in res['pads']], dropped_negative_normal=dropped,
                rank=res['rank'], n_unknown=res['n_unknown'], nullity=res['nullity'], resid=round(res['resid'], 8),
                pads=[dict(digit=p['digit'], Fn=round(p['Fn'],4), Ft=round(p['Ft'],4), ratio=round(p['ratio'],4),
                           ratio_over_mu=round(p['ratio']/MU,4), slide_flag=bool(p['ratio']/MU > 1)) for p in res['pads']],
                mean_ratio=round(float(np.mean(ratios)),4), sum_Ft_N=round(res['sum_Ft'],4), sum_Fn_N=round(float(sum(p['Fn'] for p in res['pads'])),4),
                tau_pred=clipped, torque_clipped=clip, overtravel=None)

if __name__ == '__main__':
    out = {}
    for c in L['candidates']:
        try:
            out[c['id']] = score(c)
        except Exception as ex:
            out[c['id']] = dict(error=str(ex))
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
    rows = sorted([v for v in out.values() if 'error' not in v], key=lambda v: -v['mean_ratio'])
    for v in rows:
        print(f"{v['id']:28s} mean_ratio {v['mean_ratio']:7.3f}  sumFt {v['sum_Ft_N']:7.3f} sumFn {v['sum_Fn_N']:7.3f} "
              f"null {v['nullity']} dropped {v['dropped_negative_normal']} clipped {v['torque_clipped']} "
              f"pads {[(p['digit'], p['Fn'], p['ratio']) for p in v['pads']]}")
    errs = [k for k, v in out.items() if 'error' in v]
    print('errors', errs)
