"""Tests for trimstack/self_clear.py. Run from the worktree root: python -B -m trimstack.test_self_clear
The model tests need the workcell model (TRIM_ROOT or ~/nissan_workcell_2026-12-13); they print SKIP when it is absent."""
import os
import sys

import mujoco
import numpy as np

from trimstack import self_clear as sc

SYNTH = """
<mujoco><worldbody>
  <body name="left_a" pos="0 0 0"><joint name="ja" type="free"/>
    <geom name="ga" type="sphere" size="0.05" contype="1" conaffinity="2"/></body>
  <body name="left_b" pos="0.2 0 0"><joint name="jb" type="free"/>
    <geom name="gb" type="sphere" size="0.05" contype="2" conaffinity="2"/></body>
  <body name="left_c" pos="0.0 0.2 0"><joint name="jc" type="free"/>
    <geom name="gc" type="sphere" size="0.05" contype="1" conaffinity="1"/></body>
</worldbody></mujoco>
"""

# chain: root -> child -> grandchild (zero posture: child at x=0.1, grandchild at x=0.2 (no overlap with root) or 0.02 (overlap))
CHAIN = """
<mujoco><worldbody>
  <body name="left_root" pos="0 0 0"><joint name="j0" type="free"/>
    <geom name="g0" type="sphere" size="0.05" contype="1" conaffinity="0"/>
    <body name="left_child" pos="0.1 0 0"><joint name="j1" type="hinge" axis="0 0 1"/>
      <geom name="g1" type="sphere" size="0.01" contype="1" conaffinity="0"/>
      <body name="left_grand" pos="{gx} 0 0"><joint name="j2" type="hinge" axis="0 0 1"/>
        <geom name="g2" type="sphere" size="0.01" contype="1" conaffinity="0"/></body>
    </body>
  </body>
</worldbody></mujoco>
"""


def _root():
    return os.environ.get('TRIM_ROOT') or os.path.join(os.path.expanduser('~'), 'nissan_workcell_2026-12-13')


def _have_model():
    return os.path.exists(os.path.join(_root(), 'g1_free.xml'))


def test_active_and_hidden_on_synthetic():
    m = mujoco.MjModel.from_xml_string(SYNTH)
    ga, gb, gc = [m.geom(n).id for n in ('ga', 'gb', 'gc')]
    assert sc.active(m, ga, gb)          # (1 & 2) = 0 but (2 & 2) nonzero: active through contype_b & conaffinity_a
    assert sc.active(m, ga, gc)          # (1 & 1) nonzero
    assert not sc.active(m, gb, gc)      # (2 & 1) = 0 and (1 & 2) = 0
    pairs = sc.hidden_pairs(m)
    assert pairs == [(min(gb, gc), max(gb, gc))], pairs   # siblings are not neighbours


def test_two_step_rule_on_synthetic_chain():
    # grandchild at absolute x = 0.02 (child at 0.1, offset -0.08): overlaps the root sphere (radius 0.05) at zero posture -> exception
    m = mujoco.MjModel.from_xml_string(CHAIN.format(gx=-0.08))
    ex = []
    pairs = sc.hidden_pairs(m, exceptions=ex)
    names = {(m.geom(a).name, m.geom(b).name) for a, b in pairs}
    assert ('g0', 'g2') not in names and ('g2', 'g0') not in names
    assert len(ex) == 1 and ex[0][0] == 'left_root' and ex[0][1] == 'left_grand' and ex[0][2] < 0
    # grandchild at x = 0.2: no overlap -> hidden (not an exception)
    m2 = mujoco.MjModel.from_xml_string(CHAIN.format(gx=0.1))
    ex2 = []
    pairs2 = sc.hidden_pairs(m2, exceptions=ex2)
    names2 = {(m2.geom(a).name, m2.geom(b).name) for a, b in pairs2}
    assert ('g0', 'g2') in names2 or ('g2', 'g0') in names2
    assert ex2 == []


def test_clearance_sign_and_none_on_synthetic():
    m = mujoco.MjModel.from_xml_string(SYNTH)
    gb, gc = m.geom('gb').id, m.geom('gc').id
    pairs = [(min(gb, gc), max(gb, gc))]
    q = np.zeros(m.nq)
    for k in range(3):
        q[7 * k + 3] = 1.0                      # identity quaternions
    q[7:10] = [0.2, 0.0, 0.0]
    q[14:17] = [0.0, 0.2, 0.0]                  # separated: 0.2*sqrt(2) - 0.1 m
    s, p = sc.clearance(m, q, pairs, cutoff=0.5)
    assert s is not None and abs(s - (0.2 * np.sqrt(2) - 0.1)) < 1e-6, s
    assert sc.violations(m, q, pairs, margin=0.0, cutoff=0.5) == []
    # far apart beyond the default cutoff: must report clear, not the cutoff value
    q[14:17] = [0.0, 3.0, 0.0]
    assert sc.clearance(m, q, pairs) == (None, None)
    assert sc.violations(m, q, pairs, margin=0.0) == []
    # overlapping: centres equal -> -0.1 m
    q[14:17] = [0.2, 0.0, 0.0]
    s2, _ = sc.clearance(m, q, pairs, cutoff=0.5)
    assert s2 is not None and abs(s2 - (-0.1)) < 1e-6, s2
    v = sc.violations(m, q, pairs, margin=0.0, cutoff=0.5)
    assert len(v) == 1 and v[0][0] < 0 and v[0][2] == ('left_b', 'left_c')


def test_clearance_max_selected():
    # two pairs, the smaller distance must win (guards against a max/min slip)
    m = mujoco.MjModel.from_xml_string(SYNTH)
    ga, gb, gc = [m.geom(n).id for n in ('ga', 'gb', 'gc')]
    q = np.zeros(m.nq)
    for k in range(3):
        q[7 * k + 3] = 1.0
    q[7:10] = [0.2, 0.0, 0.0]        # body b
    q[14:17] = [0.0, 0.2, 0.0]       # body c
    s_bc, _ = sc.clearance(m, q, [(min(gb, gc), max(gb, gc))], cutoff=0.5)
    s_ab, _ = sc.clearance(m, q, [(min(ga, gb), max(ga, gb))], cutoff=0.5)
    far, near = (min(ga, gb), max(ga, gb)), (min(gb, gc), max(gb, gc))
    for order in ([far, near], [near, far]):
        s_both, p_both = sc.clearance(m, q, order, cutoff=0.5)
        assert abs(s_both - min(s_bc, s_ab)) < 1e-9
        assert p_both == (near if s_bc < s_ab else far), (p_both, s_bc, s_ab)


def test_bad_qpos_raises_and_caller_data_untouched():
    m = mujoco.MjModel.from_xml_string(SYNTH)
    pairs = [(m.geom('gb').id, m.geom('gc').id)]
    for bad in (np.full(m.nq, np.nan), np.zeros(1), np.zeros(m.nq + 1)):
        try:
            sc.clearance(m, bad, pairs)
            raise AssertionError('no error for bad qpos')
        except ValueError:
            pass
    d = mujoco.MjData(m)
    d.qpos[:] = 0.5
    mujoco.mj_kinematics(m, d)
    qpos_before, xpos_before = d.qpos.copy(), d.geom_xpos.copy()
    sc.clearance(m, d.qpos.copy(), pairs, cutoff=0.5)
    sc.violations(m, d.qpos.copy(), pairs, margin=0.0, cutoff=0.5)
    assert np.array_equal(d.qpos, qpos_before) and np.array_equal(d.geom_xpos, xpos_before)
    for bad_margin, bad_cut in ((float('nan'), 0.03), (0.0, float('nan')), (0.0, float('inf'))):
        try:
            sc.violations(m, np.zeros(m.nq), pairs, margin=bad_margin, cutoff=bad_cut)
            raise AssertionError('no error for margin %s cutoff %s' % (bad_margin, bad_cut))
        except ValueError:
            pass


def test_cap_raw_distance_not_reported():
    # two parallel thin boxes 0.1 m apart: bounding spheres overlap at cutoff 0.03, true gap 0.08 m
    xml = """<mujoco><worldbody>
      <body name="left_p" pos="0 0 0"><joint name="p" type="free"/>
        <geom name="gp" type="box" size=".01 .01 .2" contype="1" conaffinity="0"/></body>
      <body name="left_q" pos="0.1 0 0"><joint name="qq" type="free"/>
        <geom name="gq" type="box" size=".01 .01 .2" contype="1" conaffinity="0"/></body>
    </worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    pairs = [(m.geom('gp').id, m.geom('gq').id)]
    q = np.zeros(m.nq)
    for k in range(2):
        q[7 * k + 3] = 1.0
    q[7:10] = [0.1, 0.0, 0.0]
    assert sc.clearance(m, q, pairs, cutoff=0.03) == (None, None)
    assert sc.violations(m, q, pairs, margin=0.0, cutoff=0.03) == []
    s, _ = sc.clearance(m, q, pairs, cutoff=0.2)
    assert abs(s - 0.08) < 1e-6, s


def test_robot_model_counts():
    if not _have_model():
        print('SKIP test_robot_model_counts: model not found')
        return
    m = sc.load_model()
    rg = sc.robot_geoms(m)
    pairs = sc.hidden_pairs(m)
    names = sc.pair_names(m, pairs)
    assert len(rg) == 55, len(rg)
    assert len(pairs) == 954, len(pairs)
    assert len(set(pairs)) == len(pairs)
    assert not any(sc.active(m, a, b) for a, b in pairs)
    assert any(set((x[0], x[2])) == {'left_wrist_yaw_link', 'left_hand_thumb_2_link'} for x in names)


if __name__ == '__main__':
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith('test_') and callable(fn):
            try:
                fn()
                print('ok', name)
            except Exception as e:  # report and fail loudly
                failed += 1
                print('FAIL', name, repr(e))
    sys.exit(1 if failed else 0)
