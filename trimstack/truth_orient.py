"""Tick truth orientation (evaluation only): base roll, pitch and yaw from the base quaternion (w, x, y, z).

Written by engine.py into tick_truth.npz columns 11:14 (roll, pitch, yaw, rad). No policy module may import this file."""
import numpy as np
from scipy.spatial.transform import Rotation


def quat_to_rpy(q):
    """(roll, pitch, yaw) in rad for a unit quaternion (w, x, y, z), intrinsic Z-Y-X (yaw, pitch, roll)."""
    w, x, y, z = (float(v) for v in q)
    yaw, pitch, roll = Rotation.from_quat([x, y, z, w]).as_euler('ZYX')
    return float(roll), float(pitch), float(yaw)
