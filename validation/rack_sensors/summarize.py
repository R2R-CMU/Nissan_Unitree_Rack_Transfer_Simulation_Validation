"""Summarize evaluate.py output. Insertion rows 14 to 60 (route row 60 is the last insert knot); release rows 61 to 78.
p95 = 1.96 sigma (Gaussian, assumed). PASS only if every insertion row is observable and the worst p95 e_part
<= 4.6 mm and worst p95 yaw <= 0.53 deg (PREREG section 6). Coverage, refusals and seeded draws are not computed here."""
import json, sys
import numpy as np

SETS = ['head_direct', 'head_chain', 'wrist_direct', 'wrist_chain', 'bracket_direct', 'bracket_cal', 'bracket_chain']
LIM_E, LIM_YAW = 4.6, 0.53

def stats(d, rows):
    e, y, yw, obs = [], [], [], 0
    for r in rows:
        x = d[str(r)][s_]
        if x.get('sig') is None:
            continue
        obs += 1
        g = x['sig']
        e.append(1.96 * g['e_part'] * 1e3); y.append(1.96 * g['y'] * 1e3); yw.append(1.96 * g['rz'] * 180 / np.pi)
    return obs, e, y, yw

def main(path):
    global s_
    d = json.load(open(path))['rows']
    ins = [r for r in range(14, 61)]; rel = [r for r in range(61, 79)]
    print('set | insertion observable | worst p95 e_part mm | median p95 e_part | worst p95 yaw deg | worst p95 y mm | release observable | release worst e_part | PASS-rule')
    for s_ in SETS:
        o1, e1, y1, w1 = stats(d, ins)
        o2, e2, _, _ = stats(d, rel)
        ok = (o1 == len(ins)) and e1 and max(e1) <= LIM_E and max(w1) <= LIM_YAW
        f = lambda a: 'n/a' if not a else f'{max(a):.2f}'
        g = lambda a: 'n/a' if not a else f'{np.median(a):.2f}'
        print(s_, '|', f'{o1}/{len(ins)}', '|', f(e1), '|', g(e1), '|', f(w1), '|', f(y1), '|', f'{o2}/{len(rel)}', '|', f(e2), '|', 'PASS' if ok else 'FAIL')

if __name__ == '__main__':
    main(sys.argv[1])
