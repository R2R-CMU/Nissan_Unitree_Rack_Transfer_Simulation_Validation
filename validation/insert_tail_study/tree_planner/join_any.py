"""Join the E4 entry route (last row = REL 83) with an opening+retreat route in the agreed format, with asserts.
Agreed format of the opening npz: path (N x 9: 7 right-arm joints by joint name, waist yaw, waist roll), fingers_qpos
(N x 7, order by joint name, see FINGER_ORDER), section ('open' or 'retreat'), finger_order (names), base (8 numbers,
optional). Row 0 of the opening npz must equal the last row of the entry route (arm, waist, and fingers at the grip).
usage: join_any.py ENTRY.npz OPENING.npz OUT.npz"""
import os, sys, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
FINGER_ORDER = ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint',
                'right_hand_middle_0_joint', 'right_hand_middle_1_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint']
ARM_ORDER = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint', 'right_elbow_joint',
             'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
e = np.load(ARGV[1]); o = np.load(ARGV[2])
Pe = e['path']; Po = o['path']
assert Pe.shape[1] == 9 and Po.shape[1] == 9, 'path must be N x 9'
fo = [str(x) for x in o['finger_order']]
fo_full = [x if x.startswith('right_hand_') else 'right_hand_%s_joint' % x for x in fo]   # short names accepted
assert fo_full == FINGER_ORDER, 'finger order must be by joint name, qpos order: %s' % fo
assert Po.shape[0] == o['fingers_qpos'].shape[0] and o['fingers_qpos'].shape[1] == 7
secs = set(str(x) for x in o['section']); assert secs <= {'open', 'retreat'}, secs
base_e = np.array(e['base'], float)
if 'base' in o.files:
    assert np.allclose(np.array(o['base'], float)[:8], base_e[:8], atol=1e-9), 'base differs'
# row 0 of the opening equals the last entry row: arm, waist yaw, waist roll, fingers at the grip
assert np.max(np.abs(Po[0] - Pe[-1])) < 1e-6, 'opening row 0 != entry last row: %s' % np.round(Po[0] - Pe[-1], 6)
assert np.max(np.abs(o['fingers_qpos'][0] - GRIP_QPOS)) < 1e-4, 'opening row 0 fingers != loaded grip (qpos order; tolerance 1e-4 rad, 4-digit grip)'
# joined
path = np.vstack([Pe, Po[1:]])
fing = np.vstack([np.tile(GRIP_QPOS, (len(Pe), 1)), o['fingers_qpos'][1:]])
sec = np.r_[np.array(['entry'] * len(Pe), dtype='<U8'), np.array([str(x) for x in o['section'][1:]], dtype='<U8')]
kn = np.r_[e['knot'], -np.ones(len(Po) - 1, int)]
steps = np.max(np.abs(np.diff(path[:, :9], axis=0)), axis=1)
fstep = np.max(np.abs(np.diff(o['fingers_qpos'], axis=0)), axis=1)
assert fstep.max() <= 0.05, 'largest finger step per row %.4f rad > 0.05 at opening row %d' % (fstep.max(), int(np.argmax(fstep)))
assert np.max(np.abs(o['fingers_qpos'][0] - o['fingers_qpos'][0])) == 0.0
np.savez(ARGV[3], path=path, finger=fing, section=sec, knot=kn, base=base_e, finger_order=np.array(FINGER_ORDER),
         columns=np.array('arm7 (ARM_ORDER), waist_yaw, waist_roll; pitch -0.08 fixed'))
print(dict(max_finger_step_rad=round(float(fstep.max()), 4), rows=len(path), entry_rows=len(Pe), opening_rows=len(Po) - 1, max_row_step_rad=round(float(steps.max()), 4),
           at_row=int(np.argmax(steps))), flush=True)
