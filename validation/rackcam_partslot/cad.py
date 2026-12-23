"""CAD scene wrapper: ray casting of a MuJoCo model for depth, geom id and surface normal (simulation only).

Used by the estimator (its own CAD instance, other trim parts hidden because their poses are not known to the
policy) and by the evaluation (a separate instance with everything visible). The model file is only read.
"""
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot

import cam

VIS_GROUPS = np.array([1, 1, 1, 0, 0, 0], np.uint8)     # visible groups (collision hulls are group 4)
HIDDEN_GROUP = 5
CUTOFF = 1e6
ROBOT_BODY_PREFIX = ('left', 'right', 'pelvis', 'torso', 'waist')


class CadScene:
    def __init__(self, model_path, part_body, part_skin, hide_other_parts=True, rack_prefix='target'):
        self.m = mj.MjModel.from_xml_path(model_path)
        self.d = mj.MjData(self.m)
        m = self.m
        self.part_body = m.body(part_body).id
        self.part_skin = m.geom(part_skin).id
        self.part_joint_adr = int(m.joint(part_body + '_free').qposadr[0])
        names = [self._bname(m.geom_bodyid[g]) for g in range(m.ngeom)]
        self.geom_body_name = names
        self.part_geoms = np.array([g for g in range(m.ngeom) if m.geom_bodyid[g] == self.part_body])
        self.rack_ids = np.array([g for g in range(m.ngeom) if names[g].startswith(rack_prefix)], int)
        self.robot_ids = np.array([g for g in range(m.ngeom) if names[g].startswith(ROBOT_BODY_PREFIX)], int)
        other = [g for g in range(m.ngeom) if names[g].startswith('part_') and m.geom_bodyid[g] != self.part_body]
        self.other_part_ids = np.array(other, int)
        if hide_other_parts:
            for g in other:
                m.geom_group[g] = HIDDEN_GROUP
        self.part_vert_local = self._skin_vertices()
        self._dirs_cache = None

    def _bname(self, b):
        return mj.mj_id2name(self.m, mj.mjtObj.mjOBJ_BODY, b) or ''

    def _skin_vertices(self):
        """Vertices of the part skin in the part body frame (mesh vertices, or the 8 corners of a box)."""
        m, g = self.m, self.part_skin
        R = np.zeros(9)
        mj.mju_quat2Mat(R, m.geom_quat[g])
        R = R.reshape(3, 3)
        if m.geom_type[g] == mj.mjtGeom.mjGEOM_BOX:
            s = m.geom_size[g]
            V = np.array([[sx, sy, sz] for sx in (-s[0], s[0]) for sy in (-s[1], s[1]) for sz in (-s[2], s[2])])
            return V @ R.T + m.geom_pos[g]
        va, vn = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
        V = m.mesh_vert[va:va + vn].astype(float)
        return V @ R.T + m.geom_pos[g]                    # in the part body frame

    def set_robot_qpos(self, qpos):
        """Robot state from encoders (full qpos vector; the part joint entries are overwritten by set_part)."""
        self.d.qpos[:] = qpos
        mj.mj_kinematics(self.m, self.d)

    def set_part(self, T):
        """Part pose T (4x4, rack frame) written into the free joint."""
        a = self.part_joint_adr
        self.d.qpos[a:a + 3] = T[:3, 3]
        q = Rot.from_matrix(T[:3, :3]).as_quat()           # x y z w
        self.d.qpos[a + 3:a + 7] = [q[3], q[0], q[1], q[2]]
        mj.mj_kinematics(self.m, self.d)

    def part_pose(self):
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[self.part_body].reshape(3, 3)
        T[:3, 3] = self.d.xpos[self.part_body]
        return T

    def part_points_world(self, T=None):
        Tp = self.part_pose() if T is None else T
        return self.part_vert_local @ Tp[:3, :3].T + Tp[:3, 3]

    def cast(self, C, flat_idx=None, groups=VIS_GROUPS):
        """Ray cast from camera C for flat pixel indices (default: all). Returns dict with
        z (depth along the optical axis, 0 where no hit), dist (ray length), gid (-1 none), hit (world points),
        normal (world, unit, not oriented)."""
        m, d = self.m, self.d
        if flat_idx is None:
            flat_idx = np.arange(cam.W * cam.H)
        dc = cam.pixel_dirs(flat_idx)                          # camera-frame unit rays
        dw = np.ascontiguousarray(dc @ C[:3, :3].T)
        n = dw.shape[0]
        pnt = np.ascontiguousarray(C[:3, 3].reshape(3, 1), dtype=np.float64)
        gid = np.full(n, -1, dtype=np.int32)
        dist = np.zeros((n, 1))
        nrm = np.zeros((3 * n, 1))
        mj.mj_multiRay(m, d, pnt, dw.reshape(-1, 1), groups, True, -1, gid.reshape(-1, 1), dist, nrm, n, CUTOFF)
        dist = dist[:, 0]
        hit = gid >= 0
        z = np.where(hit, dist * (-dc[:, 2]), 0.0)
        pts = C[:3, 3] + dw * dist[:, None]
        normal = nrm.reshape(n, 3)
        return dict(z=z, dist=dist, gid=gid, hit=hit, pts=pts, normal=normal)
