"""Rig close-end comparison (v5): the v4 rig's achieved close-end grasp (grasp_center site in the part frame) for
top_entries pillar[0] and for the hand-made pillar control, at zero perturbation, versus the pipeline lanes' achieved
close-end grasp from lane_truth. Scene-independent: the site is expressed in the part body frame.
Usage: python -I closeend_compare.py   (runs the v4 arm_rig.trial, ~10 s per entry)"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
for _v in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np
import arm_rig
import gate

ENT = json.load(open(os.path.join(HERE, 'out', 'top_entries.json')))
BLOCK = np.array([.023, -.008, 0.])
PERT = dict(dx=0., dy=0., dyaw=0., e=np.zeros(3))


def close_site(entry, use_delta=True):
    rig = arm_rig.ArmRig(tick_order=0)
    rec = []
    res = arm_rig.trial(rig, entry, PERT, 0, use_delta=use_delta, bus_hand=False, rec=rec)
    s0, e_rp, e_en, e_re, e_cl, e_li, e_ex = rig.phase_ticks(0)
    t_cl = arm_rig.T_SETTLE + (e_cl - s0) * .02
    kk = int(round((t_cl - arm_rig.T_SETTLE) / arm_rig.DT))
    row = rec[kk]
    part_p = row[0:3]; part_R = row[3:12].reshape(3, 3); site_p = row[24:27]
    return (part_R.T @ (site_p - part_p)) * 1000, res


out = {}
for name, entry in [
    ('pillar_top_entries_0', dict(shut=np.array(ENT['pillar'][0]['hand_shut']), gain=1.6,
                                 site=np.array(ENT['pillar'][0]['pick_offset']),
                                 wrist=np.array(ENT['pillar'][0]['wrist']))),
    ('pillar_hand_made_control', dict(shut=arm_rig.np.array([0., -1., -1.25, .99, 1., .99, 1.]), gain=1.6,
                                     site=BLOCK, wrist=np.eye(3)))]:
    s, res = close_site(entry)
    out[name] = dict(site_in_part_mm=[round(float(v), 1) for v in s], commanded_mm=[round(float(v) * 1000, 1) for v in entry['site']],
                     ok=res['ok'], lifted=res['lifted'], extracted=res['extracted'], dropped=res['dropped'])
    print(name, json.dumps(out[name]), flush=True)
json.dump(out, open(os.path.join(HERE, 'out', 'closeend_rig_v5.json'), 'w'), indent=1)
