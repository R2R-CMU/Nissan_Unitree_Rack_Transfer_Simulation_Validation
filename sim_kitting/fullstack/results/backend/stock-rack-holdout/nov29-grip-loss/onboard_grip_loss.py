"""Check the right-hand flexion encoders while the program commands a loaded grip."""
import numpy as np


class GripLoadMonitor:
    # A lower phase still holds the part until the explicit open command.
    holding = frozenset(('lift', 'extract', 'inspect_load', 'carry', 'orient_payload',
                         'preinsert', 'insert', 'lower'))
    loaded_rad = .05
    unloaded_rad = .032  # existing controller's two-sided grasp threshold
    loaded_seconds = .20
    empty_seconds = .40

    def __init__(self):
        self.closed_command = None
        self.reset()

    def reset(self):
        self.loaded_since = None
        self.empty_since = None
        self.armed = False

    def observe(self, t, phase, position):
        if phase not in self.holding or self.closed_command is None:
            self.reset()
            return None
        # A blocked finger falls short of its commanded closure. Thumb opposition
        # uses the two flexion joints; abduction is not a load measurement.
        gap = np.sign(self.closed_command) * (self.closed_command - position)
        thumb, fingers = float(max(gap[1:3])), float(max(gap[3:]))
        if min(thumb, fingers) > self.loaded_rad:
            if self.loaded_since is None:
                self.loaded_since = t
            if t - self.loaded_since >= self.loaded_seconds:
                self.armed = True
        else:
            self.loaded_since = None
        if self.armed and max(thumb, fingers) < self.unloaded_rad:
            if self.empty_since is None:
                self.empty_since = t
            if t - self.empty_since >= self.empty_seconds:
                return {'thumb_undertravel_rad': round(thumb,4), 'finger_undertravel_rad': round(fingers,4),
                        'continuous_unloaded_s': round(t-self.empty_since,3)}
        else:
            self.empty_since = None
        return None
