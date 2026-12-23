"""Interface only: where our own standing controller can take over the robot at the post-leg stop.

No control code here. The stage (post_leg.py) would call take_over() at the stop, the standing controller returns a
pelvis target each tick, and release() hands control back. Inputs the controller receives (policy inputs only):
joint encoders (43), pelvis gyro (3), pelvis accelerometer (3), and its own tick index. Never simulator truth.
"""
from typing import NamedTuple, Optional, Protocol

import numpy as np


class StandInputs(NamedTuple):
    joints: np.ndarray          # 43 encoder positions, this tick
    gyro: np.ndarray            # pelvis gyro, 3
    accel: np.ndarray           # pelvis accelerometer, 3
    tick: int                   # the controller's own tick index


class StandingController(Protocol):
    def take_over(self, tick: int) -> None:
        """Called once at the stop; the controller owns the robot from this tick."""

    def pelvis_target(self, inputs: StandInputs) -> Optional[np.ndarray]:
        """Pelvis target (x, y, yaw) for this tick, or None to keep the current hold."""

    def release(self, tick: int) -> None:
        """Hands control back to the caller (the stage or the destination approach)."""


class ContinuationHook:
    """Arming adapter for the chain (TRIM_INSERT_CONT with TRIM_TRANSIT_POST_LEG). It makes post_leg treat a real
    controller as present (yaw tolerance and 'docked' allowed). The take-over is NOT done here: the carry arms the
    insert continuation on the 'docked' result. pelvis_target is not built (move mode is not merged; live_move is not wired)."""

    def take_over(self, tick):
        return None

    def pelvis_target(self, inputs):
        raise NotImplementedError('pelvis target not built: move mode is not merged')

    def release(self, tick):
        return None


class NotWired:
    """Placeholder: the interface exists, nothing is taken over."""

    def take_over(self, tick):
        raise NotImplementedError('standing controller hook is interface only')

    def pelvis_target(self, inputs):
        raise NotImplementedError('standing controller hook is interface only')

    def release(self, tick):
        raise NotImplementedError('standing controller hook is interface only')
