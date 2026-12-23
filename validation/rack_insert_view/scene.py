"""Shared scene for the rack-insert view study (simulation only, read only).

Loads the planner's Workcell (trimstack/insert_route.py on dev/route2, read only, imported by path) with the
release model TRIM_ROOT/g1_free.xml, the recorded route (handover npz), the recorded finger and posture
encoders (planner data dir). The part pose is the recorded hand-to-part relation: wrist pose @ wrist_T_part.
Environment: TRIM_ROOT (release, read only), ROUTE2_DIR (dev/route2 worktree, read only),
TRIM_ROUTE_DATA (planner data dir), RACK_ROUTE (route npz). Nothing is written to these paths.
"""
import importlib.util
import os

import numpy as np
import mujoco as mj

ROUTE2_DIR = os.environ['ROUTE2_DIR']          # checkout of dev/route2 (read only)
DATA_DIR = os.environ['TRIM_ROUTE_DATA']       # planner data directory (read only)
ROUTE_NPZ = os.environ['RACK_ROUTE']           # recorded route npz (read only)
BASE = (-0.38, 0.02, 0.0)          # pelvis x, y, yaw (rack frame): planner stance, both rack front planes at x = 0

# Recorded in-hand turn (validation/december/retention/FINDINGS.md, 22 Dec 23:07, seed 9312 bench):
# 0.14 to 0.17 deg/s about a nearly constant axis. Axis and pivot as used by the planner scripts (wrist frame,
# pivot at the part origin in the wrist frame).
TURN_AXIS_W = np.array([0.78, -0.61, -0.13]) / np.linalg.norm([0.78, -0.61, -0.13])
TURN_RATE_DEG_S = 0.15


def _insert_route():
    path = os.path.join(ROUTE2_DIR, 'trimstack', 'insert_route.py')
    spec = importlib.util.spec_from_file_location('insert_route_ro', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Scene:
    def __init__(self, posture_from_recording=True):
        ir = _insert_route()
        self.ir = ir
        z = np.load(ROUTE_NPZ, allow_pickle=True)
        self.t = np.asarray(z['t'], float)
        self.q = np.asarray(z['q'], float)                    # arm 7 + waist yaw, 100 Hz
        self.W0 = np.asarray(z['wrist_T_part'], float)        # recorded hand-to-part relation
        self.F = np.asarray(z['fingers'], float)              # finger encoders (FINGER_JOINTS order)
        names = [str(n) for n in z['finger_names']]
        assert names == list(ir.FINGER_JOINTS), names
        self.enc = None
        if posture_from_recording:
            e = np.load(os.path.join(DATA_DIR, 'enc_dock4_45.npz'), allow_pickle=True)
            self.enc = dict(zip([str(n) for n in e['names']], [float(v) for v in e['values']]))
        self.cell = ir.Workcell(root=os.environ['TRIM_ROOT'])
        if self.enc:
            self.cell.set_posture(self.enc)
        self.m = self.cell.m
        self.d = self.cell.d

    def part_T(self, i, turn_T=None):
        """Part pose (4x4, rack frame) at route sample i with the recorded relation (optional extra turn)."""
        c = self.cell
        c.set_state(BASE, self.q[i, :7], self.q[i, 7], self.F)
        wp, wR = c.wrist()
        Tw = np.eye(4); Tw[:3, :3] = wR; Tw[:3, 3] = wp
        W = self.W0 if turn_T is None else turn_T @ self.W0
        return Tw @ W

    def set_part(self, i, part_T):
        c = self.cell
        c.set_state(BASE, self.q[i, :7], self.q[i, 7], self.F, part=part_T)
        return c.d

    def augment(self, boxes):
        """In-memory copy of the model with extra box geoms (no contact). boxes: list of (name, centre, half,
        rgba). Geoms with zero alpha in visible groups are moved to group 5 (not drawn, so they do not occlude).
        The release file is only read. The Workcell is pointed at the copy."""
        spec = mj.MjSpec.from_file(os.path.join(os.environ['TRIM_ROOT'], 'g1_free.xml'))
        for name, c, h, rgba in boxes:
            b = spec.worldbody.add_body(name=name + '_body', pos=[float(x) for x in c])
            b.add_geom(name=name, type=mj.mjtGeom.mjGEOM_BOX, size=[float(x) for x in h],
                       rgba=[float(x) for x in rgba], contype=0, conaffinity=0, group=1)
        m = spec.compile()
        for g in range(m.ngeom):
            if m.geom_rgba[g, 3] == 0 and m.geom_group[g] in (0, 1, 2):
                m.geom_group[g] = 5
        self.cell.m = m
        self.cell.d = mj.MjData(m)
        self.cell._geoms()
        self.m = m
        self.d = self.cell.d
        return m
