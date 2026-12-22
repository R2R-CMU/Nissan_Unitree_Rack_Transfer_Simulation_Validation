"""Finger order from the model by joint name (not from a list): the qpos index of each right-hand finger joint,
the value the checker writes (GRIP_QPOS), and a check that GRIP_QPOS by name equals the loaded grip by name."""
import os, sys, numpy as np, mujoco as mj
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
names = {}
for j in range(M2.njnt):
    n = mj.mj_id2name(M2, mj.mjtObj.mjOBJ_JOINT, j)
    adr = int(M2.jnt_qposadr[j])
    if n and 'right_hand' in n:
        names[adr] = n
for adr in range(43, 50):
    print('qpos', adr, names.get(adr))
LOADED = {'right_hand_thumb_0_joint': -0.1352, 'right_hand_thumb_1_joint': -0.5175, 'right_hand_thumb_2_joint': -1.0495,
          'right_hand_middle_0_joint': 0.2412, 'right_hand_middle_1_joint': 0.1225, 'right_hand_index_0_joint': 0.1333, 'right_hand_index_1_joint': 0.2724}
by_name = {names[a]: GRIP_QPOS[a - 43] for a in range(43, 50)}
ok = all(abs(by_name[k] - v) < 1e-9 for k, v in LOADED.items())
q = np.zeros(50); chk = Checker(np.array(pelvis_for(-0.40, 0.0, 20.0), float), -0.20)
chk.q50(np.r_[np.zeros(7), 0.0, -0.20])
print('q50 finger by name equals loaded grip:', ok, flush=True)
