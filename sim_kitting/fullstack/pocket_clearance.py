"""Constrain the open-hand exit using the measured fingers and mapped pocket walls."""
import itertools

import mujoco
import numpy as np

from .compact_cell import PITCH, cell
from .physics import rz


class PocketClearance:
    def __init__(self, model):
        corners = np.array(list(itertools.product((-1, 1), repeat=3)))
        self.shapes = []
        for geom, body in enumerate(model.geom_bodyid):
            if not model.geom_contype[geom] or not model.body(body).name.startswith('right_hand_'):
                continue
            if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = model.geom_dataid[geom]
                start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
                points = model.mesh_vert[start:start+count]
            else:
                points = corners * model.geom_size[geom]
            self.shapes.append((geom, points))
        self.offset = 0.
        self.peak_offset = 0.

    def adjust(self, job, desired):
        # In the wrist frame these vertices depend only on robot joint encoders.
        # Use the navigation estimate to put them in the surveyed shelf frame.
        data = job.data
        wrist = data.site_xpos[job.tool_id]
        rotation = rz(job.map_yaw)
        center = cell('target', job.orders[job.order_index]['target'])[1]
        lower = center - PITCH['target']/2 + .003 + .012
        upper = center + PITCH['target']/2 - .003 - .012
        bounds = []
        for geom, vertices in self.shapes:
            points = vertices @ data.geom_xmat[geom].reshape(3,3).T + (data.geom_xpos[geom] - wrist)
            future = points @ rotation.T + desired
            inside = future[future[:,0] >= .363, 1]
            if inside.size:
                bounds.append((inside.min(), inside.max()))
        shift = 0.
        if bounds:
            a = lower - min(v[0] for v in bounds)
            b = upper - max(v[1] for v in bounds)
            shift = np.clip(0., a, b) if a <= b else (a+b)/2
        shift = np.clip(shift, -.032, .032)
        self.offset += np.clip(shift-self.offset, -.002, .002)
        self.peak_offset = max(self.peak_offset, abs(float(self.offset)))
        return desired + [0., self.offset, 0.]
