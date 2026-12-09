"""Dex3 hand rig for the generator (CPU, MuJoCo). The hand is study/hand.py's exact Dex3 (wrist welded to a mocap
target); the world is the recorded rack, hall and parts (scene.py). Pads are the scene's 1.7 / .015 / .001 friction;
finger PD is the pipeline's: kp = 4.2 g, kd = .052 sqrt(g) (onboard_recovery: finger_gain g).
Frames: the wrist frame is the right_wrist_yaw_link frame; the tool point is the grasp_center site
(0.147, 0.055, 0) in that frame, as in the pipeline (tool_id = site 'grasp_center'). A library entry gives the site
position in the part frame (pick_offset) and the wrist rotation in the part frame (wrist)."""
import sys, xml.etree.ElementTree as ET
import numpy as np, mujoco
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, '/home/r2r/.local/share/r2r-grasp-lib/study')
import hand as H                      # read-only: hand_xml(), FINGERS, GRASP_SITE
import scene as S

FINGERS = H.FINGERS
S_LOCAL = np.array(H.GRASP_SITE)
HAND_ANGLES = np.array([0., -1.00, -1.25, .99, 1., .99, 1.])          # physics.HAND_ANGLES, same order
FLANGE_FINGERS = np.array([.05466633754033577, -.3187694575358134, -1.4001159433921329,
                           .615706543904643, .8955047254475249, .5515317011194181, .8526340431634897])
PINCH_Q = np.load('/home/r2r/.local/share/r2r-grasp-lib/study/pinch_contact.npy')
OVERSHOOT = np.array([0, .2, .2, .1, .1, .1, .1]) * np.sign(PINCH_Q)
PAD_R = {'pad_thumb': .013, 'pad_index': .012, 'pad_middle': .012}
APPROACH = .215; LIFT_Z = .041; EXTRACT_X = -.29; EXTRACT_Z = .042; PRE_Z = .048
TIMESTEP = .002

def quat_wxyz(R):
    x = Rot.from_matrix(R).as_quat()   # xyzw
    return np.array([x[3], x[0], x[1], x[2]])

def smoothstep(u):
    u = np.clip(u, 0., 1.)
    return 3 * u * u - 2 * u ** 3

class Rig:
    """One MuJoCo model per active part; the hand is posed by its free joint (kinematic) or welded (dynamic)."""
    def __init__(self, active, dynamic, margin=0., hull_dir=None):
        root = ET.fromstring(H.hand_xml(pad_friction=1.7, link_friction=.5, timestep=TIMESTEP))
        for g in root.iter('geom'):
            if g.get('name', '').startswith('pad_'):
                g.set('friction', '1.7 .015 .001')
        wb = root.find('worldbody')
        if hull_dir:                                  # mesh mode: the active part's hull assets
            asset = root.find('asset')
            if asset is None:
                asset = ET.SubElement(root, 'asset')
            for e in S.hull_mesh_assets(hull_dir, active):
                asset.append(e)
        for el in S.world_elements(active, dynamic, hull_dir=hull_dir):
            wb.append(el)
        if margin:
            for g in wb.iter('geom'):
                g.set('margin', str(margin))
        self.m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.active = active; self.dynamic = dynamic
        self.free = m.joint('hand_free').qposadr[0]
        self.fq = np.array([m.jnt_qposadr[m.joint('right_hand_' + f + '_joint').id] for f in FINGERS])
        self.fv = np.array([m.jnt_dofadr[m.joint('right_hand_' + f + '_joint').id] for f in FINGERS])
        self.fa = np.array([m.actuator(f).id for f in FINGERS])
        self.lim = np.array([m.jnt_actfrcrange[m.joint('right_hand_' + f + '_joint').id][1] for f in FINGERS])
        # hand bodies = subtree of 'hand'
        hb = m.body('hand').id
        self.is_hand_body = np.zeros(m.nbody, bool)
        for b in range(m.nbody):
            x = b
            while x > 0:
                if x == hb:
                    self.is_hand_body[b] = True; break
                x = m.body_parentid[x]
        self.is_hand_geom = self.is_hand_body[m.geom_bodyid]
        self.pad_ids = {n: m.geom(n).id for n in PAD_R}
        self.part_body = m.body(active).id
        self.is_part_geom = np.zeros(m.ngeom, bool)
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == self.part_body:
                self.is_part_geom[g] = True
        self.is_pad_geom = np.isin(np.arange(m.ngeom), list(self.pad_ids.values()))
        self.wrist_body = m.body('right_wrist_yaw_link').id

    # ---- poses ---------------------------------------------------------------------------------------------------
    def set_hand(self, R, wrist_pos, Q):
        d = self.d
        d.qpos[self.free:self.free + 3] = wrist_pos
        d.qpos[self.free + 3:self.free + 7] = quat_wxyz(R)
        d.qpos[self.fq] = Q
        d.qvel[:] = 0.

    def wrist_for_site(self, R, site_world):
        return site_world - R @ S_LOCAL

    def pad_positions_wrist(self, Q):
        """Pad centres in the wrist frame at finger posture Q (hand at identity)."""
        d, m = self.d, self.m
        mujoco.mj_resetData(m, d)
        d.qpos[self.free:self.free + 7] = [0, 0, 0, 1, 0, 0, 0]
        lim = m.jnt_range[[m.joint('right_hand_' + f + '_joint').id for f in FINGERS]]
        d.qpos[self.fq] = np.clip(Q, lim[:, 0], lim[:, 1])   # pinch target lies outside thumb_1's limit
        mujoco.mj_forward(m, d)
        return {n: d.geom_xpos[i].copy() for n, i in self.pad_ids.items()}

    def contacts(self):
        d, m = self.d, self.m
        out = []
        for i in range(d.ncon):
            c = d.contact[i]
            out.append((c.geom1, c.geom2, c.dist))
        return out

    def hand_contact_report(self):
        """Lists of (hand geom, other geom, dist), split into pad-vs-part (allowed at the grasp) and others."""
        pad_part, other = [], []
        for g1, g2, dist in self.contacts():   # (dist < 0 only: margin 0)
            h, o = (g1, g2) if self.is_hand_geom[g1] else ((g2, g1) if self.is_hand_geom[g2] else (None, None))
            if h is None:
                continue
            if self.is_pad_geom[h] and self.is_part_geom[o]:
                pad_part.append((h, o, dist))
            else:
                other.append((h, o, dist))
        return pad_part, other

    def kin_sweep(self, R, pick_world, Q_open, step=.002, travels=(.175,), tol=0.):
        """Open hand along the pipeline's pick motion (physics.py): reach_pre at pick + (-.215, 0, +.048); enter
        translates +x at +.048 by a travel that the pipeline takes from the robot pose, in [.175, .215] (it leaves
        'enter' once travel > .175); reach is a straight line from there to pick. Every travel in `travels` must be
        collision-free (only pad-part contact allowed at the final pose). Returns (ok, reason, travel_failed)."""
        for tr in travels:
            pre = pick_world + np.array([-APPROACH, 0, PRE_Z])
            enter_end = pick_world + np.array([-APPROACH + tr, 0, PRE_Z])
            segs = [(pre, enter_end), (enter_end, pick_world)]
            pts = []
            for a, b in segs:
                n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)))
                pts += [a + (b - a) * t for t in np.linspace(0, 1, n, endpoint=False)]
            pts.append(pick_world)
            for k, p in enumerate(pts):
                self.set_hand(R, self.wrist_for_site(R, p), Q_open)
                mujoco.mj_forward(self.m, self.d)
                pad_part, other = self.hand_contact_report()
                pad_part = [c for c in pad_part if c[2] < -tol]
                other = [c for c in other if c[2] < -tol]
                if k == len(pts) - 1:
                    if other:
                        return False, 'final_other_contact', tr
                    break
                if pad_part or other:
                    return False, 'path_contact', tr
        return True, 'ok', None

    def closed_check(self, R, pick_world, Q_closed):
        """Kinematic check at the pick with the closed posture: pads on the part, nothing else on it or the pocket."""
        self.set_hand(R, self.wrist_for_site(R, pick_world), Q_closed)
        mujoco.mj_forward(self.m, self.d)
        pad_part, other = self.hand_contact_report()
        n_pads = len({h for h, _, _ in pad_part})
        return (n_pads >= 2 and not other), n_pads, len(other)
