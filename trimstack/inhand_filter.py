"""Causal window filter over the per-frame in-hand estimates (Amendment 4f).

Consumes only frame times and per-frame estimates (4x4 wrist-to-part, or None when the per-frame
estimator refused the frame). Uses past and current frames only. Never reads truth.

Rule (pre-registered in validation/december/STUDY_PLAN.md, Amendment 4f):
- An estimate is issued at frame t only when frame t itself is accepted.
- Window: the accepted frames t_j with t - W < t_j <= t, capped at the most recent K.
- Translation: component-wise median of the window. Rotation: chordal mean (SVD projection onto SO(3)).
- Refuse (issue nothing) when the window holds fewer than M frames or when the translation spread
  max_j |t_j - median| exceeds S millimetres.
"""
from collections import deque
import numpy as np

K = 5          # most recent accepted frames in the window
W_S = 0.5      # window length in seconds (exclusive lower bound)
M = 3          # minimum accepted frames in the window
S_MM = 10.5    # maximum translation spread in millimetres
_EPS = 1e-9    # tolerance for the window boundary in seconds


def chordal_mean(Rs):
    """Project the arithmetic mean of rotation matrices onto SO(3)."""
    Mean = np.mean(np.asarray(Rs, float), axis=0)
    U, _, Vt = np.linalg.svd(Mean)
    D = np.diag([1., 1., np.linalg.det(U @ Vt)])
    return U @ D @ Vt


class WindowFilter:
    """Streaming form of the rule. Call update() once per frame, in time order."""

    def __init__(self, k=K, window_s=W_S, min_frames=M, spread_mm=S_MM):
        self.k = int(k)
        self.window_s = float(window_s)
        self.min_frames = int(min_frames)
        self.spread_mm = float(spread_mm)
        self._buf = deque()   # (t, 4x4) accepted frames, oldest first
        self._last_t = None

    def update(self, t, T):
        """Feed frame time t (s) and its per-frame estimate T (4x4, or None if refused).

        Returns None when nothing is issued, else dict(t, T, n, spread_mm).
        """
        t = float(t)
        if self._last_t is not None and t <= self._last_t:
            raise ValueError('frames must arrive in strictly increasing time order')
        self._last_t = t
        if T is None:
            return None
        self._buf.append((t, np.array(T, float)))
        # keep only what can still be in a window (time bound), then cap by count
        while self._buf and t - self._buf[0][0] >= self.window_s - _EPS:
            self._buf.popleft()
        while len(self._buf) > self.k:
            self._buf.popleft()
        n = len(self._buf)
        if n < self.min_frames:
            return None
        trans = np.array([Ti[:3, 3] for _, Ti in self._buf])
        med = np.median(trans, axis=0)
        spread = 1000. * float(np.max(np.linalg.norm(trans - med, axis=1)))
        if spread > self.spread_mm:
            return None
        out = np.eye(4)
        out[:3, :3] = chordal_mean([Ti[:3, :3] for _, Ti in self._buf])
        out[:3, 3] = med
        return dict(t=t, T=out, n=n, spread_mm=spread)


def filter_sequence(times, estimates, **params):
    """Batch form: outputs[i] is the issued estimate at frame i (or None). Same rule as WindowFilter."""
    f = WindowFilter(**params)
    return [f.update(t, T) for t, T in zip(times, estimates)]
