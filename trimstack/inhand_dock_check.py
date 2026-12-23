"""Sensor-only acceptance check for refined wrist-to-part poses (development rule, default off).

Input per start: the refinement result from one start (4x4 pose or None), the number of visible correspondences used
and the final band residual RMS. No truth is read. A pose is accepted only when enough starts reached a usable fit and
those usable poses agree with each other. The consensus pose is the usable pose with the most members within 1 mm.
Thresholds were chosen on development frames (closeout-s7-r1 at 48.0 and 51.4 s) and must be re-chosen if the
refinement changes.
"""
import numpy as np

RULE = dict(n_used_min=1500, rms_max_mm=0.5, k_min=6, spread_max_mm=1.0, member_mm=1.0)


def accept_dock(starts, rule=RULE):
    """starts: list of dicts with keys 'T' (4x4 or None), 'n_used' (int), 'rms_mm' (float or None).
    Returns dict(ok, reason, T, members, spread_mm)."""
    usable = [np.asarray(s['T'], float) for s in starts
              if s.get('T') is not None and s.get('n_used', 0) >= rule['n_used_min']
              and s.get('rms_mm') is not None and s['rms_mm'] <= rule['rms_max_mm']]
    if len(usable) < rule['k_min']:
        return dict(ok=False, reason='too few usable starts', T=None, members=len(usable), spread_mm=None)
    spread = max(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000. for i, a in enumerate(usable) for b in usable[i + 1:])
    if spread > rule['spread_max_mm']:
        return dict(ok=False, reason='starts disagree', T=None, members=len(usable), spread_mm=float(spread))
    best = max(range(len(usable)), key=lambda i: sum(
        np.linalg.norm(usable[i][:3, 3] - b[:3, 3]) * 1000. <= rule['member_mm'] for b in usable))
    mem = [b for b in usable if np.linalg.norm(usable[best][:3, 3] - b[:3, 3]) * 1000. <= rule['member_mm']]
    T = np.eye(4)
    T[:3, 3] = np.mean([b[:3, 3] for b in mem], axis=0)
    from scipy.spatial.transform import Rotation
    T[:3, :3] = Rotation.from_matrix([b[:3, :3] for b in mem]).mean().as_matrix()
    return dict(ok=True, reason='consistent', T=T, members=len(mem), spread_mm=float(spread))
