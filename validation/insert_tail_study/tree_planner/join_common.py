"""Per-row checker setup for a joined route: entry rows use the part pose from the hand (INH); opening and retreat rows use a
FROZEN part pose: case A = release pose (last entry row), case B = rest pose (release pose lowered by the gap to the shelf).
Hand-part clearance is checked only in retreat rows (fingers are still on the part during the opening)."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import plan_tree as PT

def frozen_poses(chk, last_entry_row, gap_m):
    chk.set_state(last_entry_row)
    o, R = chk.part_pose(last_entry_row)
    q = Rot.from_matrix(R).as_quat()[[3, 0, 1, 2]]
    A = (np.array(o, float), q)
    B = (np.array(o, float) - np.array([0.0, 0.0, gap_m]), q)
    return {'A': A, 'B': B}

def setup_row(chk, row, section, kn, finger, case, poses):
    chk.release = bool(section != 'entry' or kn >= 66)
    chk.finger = finger
    chk.part_offset = None
    if section == 'entry':
        chk.frozen_pose = None; chk.hand_part_check = False
    else:
        chk.frozen_pose = poses[case]
        chk.hand_part_check = (section == 'retreat')
