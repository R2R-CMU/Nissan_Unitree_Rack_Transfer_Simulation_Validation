"""Raise move: geometry, clearance, grip-moment and balance checks for the carried trim part (offline, kinematic only).

No simulation is stepped. Every quantity is evaluated with mj_kinematics / mj_comPos / mj_geomDistance on a model
whose qpos is set from the joint vectors passed in. Frame: planner frame, destination rack plane at x = 0, robot at
x = -range, y lateral, yaw = heading (rad about z).

Environment:
  TRIM_ROOT   workcell root (read only). The model is TRIM_ROOT/g1_free.xml (the engine stocked scene); relative mesh paths are rewritten in
              memory to absolute paths under TRIM_ROOT (nothing is written to disk).
"""
import os, re, math
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

ROOT = os.environ.get('TRIM_ROOT', '')      # workcell root (read only); must be set when the model is used

# ---- right arm, waist and hand joint names (order of the route file) -----------------------------------------
ARM_JOINTS = ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
              'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint']
WAIST_JOINTS = ['waist_yaw_joint', 'waist_roll_joint']
WAIST_PITCH_JOINT = 'waist_pitch_joint'
PITCH_FIXED = -0.08                     # the timed route fixes the waist pitch at -0.08
# right Dex3 fingers in qpos order (thumb0 thumb1 thumb2 middle0 middle1 index0 index1), as the route file records them
FINGER_JOINTS = ['right_hand_thumb_0_joint', 'right_hand_thumb_1_joint', 'right_hand_thumb_2_joint',
                 'right_hand_middle_0_joint', 'right_hand_middle_1_joint', 'right_hand_index_0_joint', 'right_hand_index_1_joint']
GRIP_QPOS = np.array([-0.1352, -0.5175, -1.0495, 0.2412, 0.1225, 0.1333, 0.2724])
PART_BODY = 'part_S15'                  # carried part (slot S15 in the recorded walks)
PART_MASS = 0.135
G = 9.81
# In-hand pose of the part relative to right_wrist_yaw_link (4x4), measured at carry posture (walk row 488)
INH_POS = np.array([0.3076, 0.0791, -0.0779])
INH_ROTVEC_DEG = np.array([-67.3455, 13.4347, 23.3774])
# Joint vectors of the carry posture (walk row 488 of ctl-s9312-off, which reproduces the stated difference vector)
CARRY_ARM = np.array([1.04857, -0.55076, -0.47828, -0.14349, -0.00535, -0.02253, 0.00152])
CARRY_WAIST = np.array([-0.00068, 0.00293])
CARRY_PITCH = -0.00061
# Route row 0 (route_E4_timed_v3.npz, path row 0): arm and waist yaw/roll; pitch is -0.08 (fixed by the route)
ROW0_ARM = np.array([2.15042453, -0.10278958, -0.97670909, -0.35581431, -1.74422065, 0.41176013, -1.58193667])
ROW0_WAIST = np.array([-0.2, -0.2])
JOINT_MARGIN = 0.03
BACKGROUND = {'left_hip_pitch_joint': -0.31013, 'left_hip_roll_joint': -0.00031, 'left_hip_yaw_joint': -0.00014, 'left_knee_joint': 0.66718, 'left_ankle_pitch_joint': -0.36042, 'left_ankle_roll_joint': -0.00022, 'right_hip_pitch_joint': -0.31043, 'right_hip_roll_joint': -0.00031, 'right_hip_yaw_joint': -0.00015, 'right_knee_joint': 0.66816, 'right_ankle_pitch_joint': -0.3611, 'right_ankle_roll_joint': -0.00024, 'left_shoulder_pitch_joint': 0.36076, 'left_shoulder_roll_joint': 0.11978, 'left_shoulder_yaw_joint': -3e-05, 'left_elbow_joint': 1.12028, 'left_wrist_roll_joint': 0.0, 'left_wrist_pitch_joint': 0.0002, 'left_wrist_yaw_joint': -2e-05}
# legs and left arm of the carry posture (walk row 488); background for every state

def in_hand_T(pos=INH_POS, rotvec_deg=INH_ROTVEC_DEG):
    T = np.eye(4); T[:3, :3] = Rot.from_rotvec(np.radians(rotvec_deg)).as_matrix(); T[:3, 3] = pos
    return T

# ---- model -------------------------------------------------------------------------------------------------------
_CACHE = {}
def load_model(scene=None):
    scene = scene or os.path.join(ROOT, 'g1_free.xml')
    if scene in _CACHE:
        return _CACHE[scene]
    text = open(scene, 'r').read()
    text = re.sub(r'file="(?![/])', 'file="' + ROOT.rstrip('/') + '/', text)
    m = mj.MjModel.from_xml_string(text)
    d = mj.MjData(m)
    _CACHE[scene] = (m, d)
    return m, d

# ---- geometry classes ------------------------------------------------------------------------------------------
ARM_CLASSES = ('rsh', 'elbow', 'wrist', 'wristyaw', 'hand')
def classify_body(name):
    if name == 'world':
        return 'floor'
    if name == PART_BODY:
        return 'part'
    if name in ('source_cart', 'target_cart'):
        return 'rack'
    if name.startswith('part_S'):
        return 'other'           # the other parts in the pigeonholes: not checked here (reported separately)
    if name.startswith('right_hand'):
        return 'hand'
    if name.startswith('right_wrist_yaw'):
        return 'wristyaw'
    if name.startswith('right_wrist'):
        return 'wrist'
    if name.startswith('right_elbow'):
        return 'elbow'
    if name.startswith('right_shoulder'):
        return 'rsh'
    if name.startswith('left_') and any(s in name for s in ('shoulder', 'elbow', 'wrist', 'hand')):
        return 'larm'
    if any(s in name for s in ('hip', 'knee', 'ankle')):
        return 'leg'
    if name in ('pelvis', 'waist_yaw_link', 'waist_roll_link', 'torso_link'):
        return 'torso'
    return 'other_body'

# clearance thresholds in metres by unordered class pair; pairs not listed are not checked
def _thresholds():
    th = {}
    def s(a, b, v):
        th[tuple(sorted((a, b)))] = v
    for c in ARM_CLASSES + ('part',):
        s(c, 'rack', 0.030)                     # arm, hand and part against the destination rack
    for c in ARM_CLASSES:
        for b in ('torso', 'leg', 'larm'):
            s(c, b, 0.005)                      # arm and hand to torso, legs, left arm (project rule 5 mm)
    s('part', 'torso', 0.015); s('part', 'leg', 0.015); s('part', 'larm', 0.015)   # part to body parts
    s('larm', 'rack', 0.030)                    # left arm against the destination rack (added after review)
    for c in ('rsh', 'elbow', 'wrist'):
        s('part', c, 0.010)                     # part to free arm links (hand and wrist yaw are in-hand contacts)
    for b in ('torso', 'leg'):
        s('rack', b, 0.030)                     # body against the destination rack
    return th
THRESH = _thresholds()
# pairs that are allowed to touch (in-hand contacts and the arm's own links): never checked
IN_HAND = {('hand', 'part'), ('part', 'wristyaw')}

class Clearance:
    """Holds a model; set_state(base, arm, waist, pitch, fingers, part_T) and evaluate() return per-class minima."""
    def __init__(self, scene=None):
        self.m, self.d = load_model(scene)
        m = self.m
        self.geom_cls = [classify_body(m.body(m.geom_bodyid[g]).name) for g in range(m.ngeom)]
        self.collide = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.j = {n: int(m.jnt_qposadr[m.joint(n).id]) for n in ARM_JOINTS + WAIST_JOINTS + [WAIST_PITCH_JOINT] + FINGER_JOINTS}
        self.left = {}
        for i in range(m.njnt):
            n = m.joint(i).name
            if n.startswith('left_') or any(s in n for s in ('hip', 'knee', 'ankle')):
                self.left[n] = int(m.jnt_qposadr[i])
        self.part_adr = int(m.jnt_qposadr[m.joint(PART_BODY + '_free').id])
        self.wrist = m.body('right_wrist_yaw_link').id
        self.part = m.body(PART_BODY).id
        self.rack_geoms = [g for g in self.collide if self.geom_cls[g] == 'rack']
        self.cls_of = self.geom_cls

    def set_state(self, base7, arm7, waist2, pitch, part_T=None, fingers=None, left_q=None, leg_q=None):
        d, m = self.d, self.m
        d.qpos[:7] = base7
        for n, v in zip(ARM_JOINTS, arm7): d.qpos[self.j[n]] = v
        for n, v in zip(WAIST_JOINTS, waist2): d.qpos[self.j[n]] = v
        d.qpos[self.j[WAIST_PITCH_JOINT]] = pitch
        for n, v in zip(FINGER_JOINTS, GRIP_QPOS if fingers is None else fingers): d.qpos[self.j[n]] = v
        for n, v in (BACKGROUND if left_q is None else left_q).items(): d.qpos[self.left[n]] = v
        mj.mj_kinematics(m, d)
        T = np.eye(4); T[:3, :3] = d.xmat[self.wrist].reshape(3, 3); T[:3, 3] = d.xpos[self.wrist]
        P = T @ (in_hand_T() if part_T is None else part_T)
        d.qpos[self.part_adr:self.part_adr + 3] = P[:3, 3]
        d.qpos[self.part_adr + 3:self.part_adr + 7] = Rot.from_matrix(P[:3, :3]).as_quat()[[3, 0, 1, 2]]
        mj.mj_kinematics(m, d)
        self.T_hand = T
        return T

    def _by_class(self):
        if not hasattr(self, '_cls_geoms'):
            out = {}
            for g in self.collide:
                out.setdefault(self.cls_of[g], []).append(g)
            self._cls_geoms = {k: np.array(v, int) for k, v in out.items()}
        return self._cls_geoms

    def evaluate(self):
        """Per checked class pair: (min distance m, 'geomA|geomB' of the minimum). Also returns violations.

        Candidate pairs are prefiltered with bounding spheres (geom_rbound) and then measured with mj_geomDistance
        (kinematic distance, no contact solver). Pairs in IN_HAND and pairs with the 'other' or floor classes are skipped.
        """
        m, d = self.m, self.d
        best = {}
        cen, rb = d.geom_xpos, m.geom_rbound
        fromto = np.zeros(6)
        byc = self._by_class()
        for key, lim in THRESH.items():
            if key in IN_HAND:
                continue
            ca, cb = key
            if ca not in byc or cb not in byc:
                continue
            A, B = byc[ca], byc[cb]
            dc = np.linalg.norm(cen[A][:, None, :] - cen[B][None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
            ia, ib = np.nonzero(dc < lim + 0.02)
            for i, j in zip(ia, ib):
                a, b = int(A[i]), int(B[j])
                if a == b or m.geom_bodyid[a] == m.geom_bodyid[b]:
                    continue
                dist = mj.mj_geomDistance(m, d, a, b, 0.2, fromto)
                if key not in best or dist < best[key][0]:
                    best[key] = (float(dist), '%s|%s' % (self._gname(a), self._gname(b)))
        viol = [(k, v[0], v[1]) for k, v in best.items() if v[0] < THRESH[k]]
        return best, viol

    def _gname(self, g):
        n = self.m.geom(g).name
        return n if n else '%s#%d' % (self.m.body(self.m.geom_bodyid[g]).name, g)
