"""Experimental contact manifold reduction for idle stock sitting on a flat shelf.

All workpieces are free. Every matching pair is collision-tested every substep. For a
flat stock/shelf support patch, retain the extremal generated points in eight horizontal
directions and the deepest point. Grasp, active workpiece, rack edge, sloped guide,
self-collision, and floor contacts retain their full original manifolds.
"""

from importlib.metadata import version

import numpy as np
import warp as wp
from mujoco_warp._src import collision_driver, constraint, forward, sensor, smooth
from mujoco_warp._src.types import EnableBit


@wp.func
def pointscope(
    pair: wp.vec2i,
    frame: wp.mat33,
    part_ids: wp.array(dtype=int),
    shelves: wp.array(dtype=int),
    active: wp.array(dtype=int),
):
    p = part_ids[pair[0]]
    s = shelves[pair[1]]
    normal_z = -frame[0, 2]
    if p < 0:
        p = part_ids[pair[1]]
        s = shelves[pair[0]]
        normal_z = frame[0, 2]
    if p == active[0] or normal_z < 0.999:
        p = -1
    return wp.vec2i(p, s)


@wp.func
def rank(pos: wp.vec3, depth: float, direction: int, index: int):
    score = -depth
    if direction < 8:
        a = float(direction) * 0.78539816339
        score = pos[0] * wp.cos(a) + pos[1] * wp.sin(a)
    # 0.05 mm bins, then a deterministic tie-break within this narrowphase result.
    return int(score * 20000.0) * 2048 + 2047 - index


@wp.kernel
def rank_points(
    ncon: wp.array(dtype=int),
    pair: wp.array(dtype=wp.vec2i),
    frame: wp.array(dtype=wp.mat33),
    pos: wp.array(dtype=wp.vec3),
    dist: wp.array(dtype=float),
    margin: wp.array(dtype=float),
    kinds: wp.array(dtype=int),
    part_ids: wp.array(dtype=int),
    shelves: wp.array(dtype=int),
    active: wp.array(dtype=int),
    best: wp.array3d(dtype=int),
):
    i = wp.tid()
    if i < ncon[0] and dist[i] < margin[i] and kinds[i] & 1:
        patch = pointscope(pair[i], frame[i], part_ids, shelves, active)
        if patch[0] >= 0 and patch[1] >= 0:
            for k in range(9):
                wp.atomic_max(best, patch[0], patch[1], k, rank(pos[i], dist[i], k, i))


@wp.kernel
def apply_patch(
    ncon: wp.array(dtype=int),
    pair: wp.array(dtype=wp.vec2i),
    frame: wp.array(dtype=wp.mat33),
    pos: wp.array(dtype=wp.vec3),
    dist: wp.array(dtype=float),
    margin: wp.array(dtype=float),
    kinds: wp.array(dtype=int),
    part_ids: wp.array(dtype=int),
    shelves: wp.array(dtype=int),
    active: wp.array(dtype=int),
    best: wp.array3d(dtype=int),
    rows: wp.array2d(dtype=int),
    counts: wp.array(dtype=int),
):
    i = wp.tid()
    if i < ncon[0] and dist[i] < margin[i] and kinds[i] & 1:
        patch = pointscope(pair[i], frame[i], part_ids, shelves, active)
        if patch[0] >= 0 and patch[1] >= 0:
            keep = bool(False)  # noqa: UP018 - a mutable Warp kernel variable
            for k in range(9):
                if rank(pos[i], dist[i], k, i) == best[patch[0], patch[1], k]:
                    keep = True
            if not keep:
                kinds[i] = kinds[i] & ~1
                for j in range(rows.shape[1]):
                    rows[i, j] = -1
                wp.atomic_add(counts, 0, 1)


class RestingStockManifolds:
    """Insert a limited inactive-stock shelf manifold between collision and constraint setup."""

    def __init__(self, job, engine):
        if version("mujoco-warp") != "3.5.0":
            raise ValueError(
                "This opt-in manifold experiment matches MuJoCo Warp 3.5.0."
            )
        self.by_name = {name: i for i, name in enumerate(engine._ordered_parts)}
        surfaces = [
            i
            for i, name in enumerate(engine.geom_names)
            if name.startswith(("source_", "target_")) and name.endswith("_shelf")
        ]
        if len(self.by_name) < 2 or not surfaces or engine.data.naconmax >= 2048:
            raise ValueError("Expected a small fully stocked rack scene.")
        shelves = np.full(job.model.ngeom, -1, np.int32)
        for i, g in enumerate(surfaces):
            shelves[g] = i
        self.shelves = wp.array(shelves, dtype=int)
        self.active = wp.array([self.by_name[job.part_name]], dtype=int)
        self.last = job.part_name
        self.best = wp.empty((len(self.by_name), len(surfaces), 9), dtype=int)
        self.count = wp.zeros(1, dtype=int)
        c = engine.data.contact
        self.inputs = [
            engine.data.nacon,
            c.geom,
            c.frame,
            c.pos,
            c.dist,
            c.includemargin,
            c.type,
            engine._part_geom,
            self.shelves,
            self.active,
            self.best,
        ]
        self.engine = engine

    def select(self, part_name):
        if self.last != part_name:
            self.active.assign(np.asarray([self.by_name[part_name]], np.int32))
            self.last = part_name

    def step1(self, *, fused=False):
        m, d = self.engine.model, self.engine.data
        # These are the same upstream calls as step1/fwd_position in the pinned engine.
        # The only extra calls run between narrowphase and constraint assembly.
        if m.opt.enableflags & EnableBit.ENERGY or not m.opt.run_collision_detection:
            raise ValueError(
                "This experiment requires the standard rack physics configuration."
            )
        smooth.kinematics(m, d)
        smooth.com_pos(m, d)
        smooth.camlight(m, d)
        smooth.flex(m, d)
        smooth.tendon(m, d)
        smooth.crb(m, d)
        smooth.tendon_armature(m, d)
        if not fused:
            smooth.factor_m(m, d)
        collision_driver.collision(m, d)
        self.best.fill_(-2147483648)
        wp.launch(rank_points, dim=d.naconmax, inputs=self.inputs)
        wp.launch(
            apply_patch,
            dim=d.naconmax,
            inputs=[*self.inputs, d.contact.efc_address, self.count],
        )
        constraint.make_constraint(m, d)
        smooth.transmission(m, d)
        if not fused:
            d.sensordata.zero_()
            sensor.sensor_pos(m, d)
            d.energy.zero_()
        forward.fwd_velocity(m, d)
        if not fused:
            sensor.sensor_vel(m, d)
