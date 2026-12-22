"""Route file for E4 (geometry only): per point the right wrist (wrist yaw link) pose in the RACK frame
(rack = target_cart body frame), the 7 right-arm joints, waist yaw, waist roll, waist pitch, section, knot.
Exact base pose (x -0.40, y 0, yaw 20 deg) stored as well. No balance, no part motion in the hand.
usage: route_file.py JOINED_V2.npz OUT.npz"""
import os, sys, numpy as np
ARGV = list(sys.argv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_tree import *
from scipy.spatial.transform import Rotation as Rot
z = np.load(ARGV[1]); P = z['path']; base = np.array(z['base'], float)
chk = Checker(base, -0.20)
RACK = M2.body('target_cart').id
pos = []; quat = []
for q in P:
    chk.set_state(q)
    Tw_p = D2.xpos[WRIST_BODY].copy(); Tw_R = D2.xmat[WRIST_BODY].reshape(3, 3).copy()
    Tr_p = D2.xpos[RACK].copy(); Tr_R = D2.xmat[RACK].reshape(3, 3).copy()
    p = Tr_R.T @ (Tw_p - Tr_p); R = Tr_R.T @ Tw_R
    pos.append(p); quat.append(Rot.from_matrix(R).as_quat())
pos = np.array(pos); quat = np.array(quat)
out = dict(wrist_rack_pos_m=pos, wrist_rack_quat_xyzw=quat, arm7=P[:, :7], waist_yaw=P[:, 7], waist_roll=P[:, 8] if P.shape[1] > 8 else np.full(len(P), -0.20),
           waist_pitch=np.full(len(P), PITCH), section=z['section'], knot=z['knot'], dz_fk_m=z['dz'] if 'dz' in z.files else np.zeros(len(P)),
           base_x_y_yaw_deg=np.array([-0.40, 0.0, 20.0]), base_pose=base,
           frame_note=np.array('wrist_rack: right_wrist_yaw_link pose in target_cart body frame; quaternion xyzw; geometry only, no balance, no part motion in the hand'))
np.savez(ARGV[2], **out)
print('rows', len(P), 'wrist rack pos range (m)', np.round(pos.min(0), 3), np.round(pos.max(0), 3), flush=True)
