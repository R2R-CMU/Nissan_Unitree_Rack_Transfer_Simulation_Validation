"""Post-run physical diagnosis from the saved plant trajectory. Scoring side only; never used by control.

For the ordered part of a lane run: when opposed right-hand contact began and ended, in which controller
phase it ended, and where the part finished (held / source rack / target rack / floor / free).
"""
import json, sys
from pathlib import Path
import mujoco, numpy as np
from sim_kitting.fullstack.nissan_parts import register_nissan_parts


def diagnose(folder):
    folder = Path(folder)
    register_nissan_parts()
    model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    d = mujoco.MjData(model)
    tr = np.load(folder/'trajectory.npz')
    score = json.loads((folder/'onboard-score.json').read_text())
    names = [model.body(b).name for b in model.geom_bodyid]
    gname = [model.geom(g).name for g in range(model.ngeom)]
    thumb = np.array(['right_hand_thumb' in n for n in names])
    fingers = np.array([n.startswith('right_hand_') and 'thumb' not in n and 'palm' not in n for n in names])
    hand = np.array([n.startswith('right_hand_') or n == 'right_wrist_yaw_link' for n in names])
    src = np.array([g.startswith('source') for g in gname]); dst = np.array([g.startswith('target') for g in gname])
    floor = model.geom('floor').id
    rows = []
    for k in sorted(set(tr['order_index'])):
        idx = np.flatnonzero(tr['order_index'] == k)
        unit = str(tr['active_part'][idx[0]]); body = model.body(unit).id
        opposed = np.zeros(len(idx), bool); anyhand = np.zeros(len(idx), bool); on_src = np.zeros(len(idx), bool); z = np.zeros(len(idx))
        for n, i in enumerate(idx):
            d.qpos[:] = tr['qpos'][i]; mujoco.mj_kinematics(model, d); mujoco.mj_comPos(model, d); mujoco.mj_collision(model, d)
            pair = d.contact.geom[:d.ncon]; side = model.geom_bodyid[pair] == body
            sel = (side[:, 0] | side[:, 1]) & (d.contact.dist[:d.ncon] <= .0005)
            nb = np.where(side[sel, 0], pair[sel, 1], pair[sel, 0])
            opposed[n] = thumb[nb].any() and fingers[nb].any(); anyhand[n] = hand[nb].any(); on_src[n] = src[nb].any(); z[n] = d.xpos[body, 2]
        final = dict(hand=bool(anyhand[-1]), opposed=bool(opposed[-1]), source=bool(on_src[-1]), target=bool(dst[nb].any()), floor=bool((nb == floor).any()))
        t = tr['time'][idx]; ph = tr['phase'][idx]
        held = np.flatnonzero(opposed)
        row = dict(run=folder.name, order=int(k), unit=unit, stop=score['by_order'][int(k)]['stop'], accepted=score['by_order'][int(k)]['accepted'],
                   drop=score['by_order'][int(k)]['drop'], final=final, final_z=round(float(z[-1]), 3))
        if len(held):
            a, b = held[0], held[-1]
            # longest loss of opposition between first and last grip sample
            row.update(first_opposed_s=round(float(t[a]), 2), first_opposed_phase=str(ph[a]), last_opposed_s=round(float(t[b]), 2),
                       last_opposed_phase=str(ph[b]), opposed_fraction_between=round(float(opposed[a:b+1].mean()), 3),
                       cleared_source_while_opposed=bool((opposed & ~on_src).any()),
                       end_s=round(float(t[-1]), 2))
        else:
            row.update(first_opposed_s=None, end_s=round(float(t[-1]), 2))
        if final['opposed'] or (final['hand'] and not final['source'] and not final['floor'] and not final['target']): state = 'held'
        elif final['floor']: state = 'floor'
        elif final['target']: state = 'target_rack'
        elif final['source']: state = 'source_rack'
        else: state = 'free'
        row['final_state'] = state
        rows.append(row)
    return rows


if __name__ == '__main__':
    for f in sys.argv[1:]:
        for r in diagnose(f): print(json.dumps(r))
