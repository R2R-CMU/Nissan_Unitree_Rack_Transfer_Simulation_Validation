"""Torso-pair order for the waist search, from the carry-start reach map (development, default off).

The map (validation/insert_tail_study/reach_map_d01_part1_carry_start_20261221.json, dev/insert-reach) records, for each
plannable dock cell at a measured tilt, the torso pair the planner accepted there. trimstack/reach_pair_table.json holds
those pairs. A planner base (the policy's dock estimate through base_estimate) is converted to a map cell, and the pair
recorded at that cell (at either tilt) is tried first. Pairs not recorded there keep the search's own order.

Conversion (fitted on 29 matched runs of reach_map_d01_part1_20261220.json, realised dock ends against the last dest_log
estimate; run f61-s9305-r1 excluded as an outlier):
  cell range_mm   = RANGE_SUM_MM - estimate range_mm     (median sum 510.0; sd 1.0 mm)
  cell lateral_mm = estimate lateral_mm - LATERAL_DIFF_MM (median difference 72.0; sd 0.9 mm)
  cell yaw_deg    = estimate gate yaw in degrees          (median difference -0.04 deg; sd 0.24 deg). The planner base
                    carries no gate yaw, so the lookup ignores yaw and uses every recorded yaw at the (range, lateral) point.
The residual spread is the dock estimate noise, so the constants are the nominal dock of the map (offset from which the
cells are measured). Tilt: the table has two tilts; both are used (the nearest cell at each), since the IMU tilt at the
dock is not passed to the planner.
Gate: TRIM_PLACE_REACH_PAIR_ORDER=1 (default off). It only changes the order of the candidate pairs.
"""
import json
import math
import os

import numpy as np

RANGE_SUM_MM = 510.0        # cell range = RANGE_SUM_MM - estimate range (mm)
LATERAL_DIFF_MM = 72.0      # cell lateral = estimate lateral - LATERAL_DIFF_MM (mm)
RANGE_STEP_MM, LATERAL_STEP_MM, YAW_STEP_DEG = 50, 25, 4   # map grid steps (range_mm, lateral_mm, yaw_deg)
RANGE_GRID_MM = (-100, 100)
LATERAL_GRID_MM = (-150, 150)
YAW_GRID_DEG = (-8, 8)
TABLE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'reach_pair_table.json')
_TABLE = None


def _table():
    global _TABLE
    if _TABLE is None:
        with open(TABLE_PATH) as f:
            _TABLE = json.load(f)['tilts']
    return _TABLE


def base_to_cell(base):
    """Map cell (range_mm, lateral_mm, yaw_deg) of a planner base (x = -b, y, z, quaternion wxyz)."""
    b = float(base[0])
    lat = float(base[1])
    qw, qx, qy, qz = (float(v) for v in base[3:7])
    yaw = math.degrees(2. * math.atan2(qz, qw))
    return (RANGE_SUM_MM + 1e3 * b, 1e3 * lat - LATERAL_DIFF_MM, yaw)


def _nearest(v, lo, hi, step):
    return min(max(round(v / step) * step, lo), hi)


def nearest_range_lateral(base):
    """Nearest map (range_mm, lateral_mm) grid point for a planner base. The yaw is not in the base (the map's yaw is the
    gate yaw, which the planner does not receive), so the cells of every recorded yaw at this point are used."""
    r, la, _ = base_to_cell(base)
    return (_nearest(r, RANGE_GRID_MM[0], RANGE_GRID_MM[1], RANGE_STEP_MM),
            _nearest(la, LATERAL_GRID_MM[0], LATERAL_GRID_MM[1], LATERAL_STEP_MM))


def recorded_pairs(base):
    """Pairs the map recorded at the nearest (range, lateral) point, over both tilts and every recorded yaw:
    [(align, end), ...] in table order."""
    rng, lat = nearest_range_lateral(base)
    out = []
    for tilt in _table().values():
        for key, pairs in tilt['cells'].items():
            r, la, _ = (int(v) for v in key.split(','))
            if r != rng or la != lat:
                continue
            for align, end in pairs:
                out.append((tuple(np.round(align, 4)), tuple(np.round(end, 4))))
    return out
