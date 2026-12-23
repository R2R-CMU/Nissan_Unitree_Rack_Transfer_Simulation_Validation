"""Reaction to a guard alarm during the withdrawal after a release (pure function, no simulator).
Rules: alarm while the fingers are open -> stop on the withdrawal path, hold 0.5 s, new baseline with the arm at rest,
continue at half speed. A second alarm after that -> stop and report 'hand not free'. Never move back along the insertion path
once the fingers are open. An alarm before the release keeps the old behaviour ('old_backoff', unchanged)."""
from dataclasses import dataclass, replace

HOLD_S = 0.5        # stop on the withdrawal path
REBASE_S = 0.3      # new baseline window with the arm at rest
SLOW = 0.5          # speed factor after the new baseline

@dataclass(frozen=True)
class RState:
    mode: str = 'idle'          # idle (before release), run (withdrawal, full speed), hold, rebase, slow, not_free
    t_mode: float = 0.0         # time the current mode started
    n_alarm: int = 0            # alarms counted since the fingers opened
    speed: float = 1.0          # speed factor for the withdrawal path
    cmd: str = 'follow'         # follow | hold | old_backoff | report_not_free

def step(s: RState, t: float, alarm: bool, fingers_open: bool, arm_at_rest: bool) -> RState:
    """One causal tick. fingers_open: True once the opening has begun (the release is done for the hand).
    arm_at_rest: True when the arm speed is below the rest threshold (checked by the caller)."""
    if s.mode == 'not_free':
        return replace(s, cmd='report_not_free')
    if s.mode == 'old':
        return replace(s, cmd='old_backoff')                          # sticky: the old back-off runs
    if not fingers_open:
        if alarm:
            return replace(s, mode='old', cmd='old_backoff')          # alarm before the release: old behaviour
        return replace(s, mode='idle', cmd='follow')
    if s.mode == 'idle':
        s = RState(mode='run', t_mode=t, n_alarm=0, speed=1.0, cmd='follow')
    if alarm:
        n = s.n_alarm + 1
        if n >= 2:
            return RState(mode='not_free', t_mode=t, n_alarm=n, speed=0.0, cmd='report_not_free')
        return RState(mode='hold', t_mode=t, n_alarm=n, speed=0.0, cmd='hold')
    if s.mode == 'hold':
        if t - s.t_mode >= HOLD_S:
            return replace(s, mode='rebase', t_mode=t, speed=0.0, cmd='hold')
        return replace(s, cmd='hold')
    if s.mode == 'rebase':
        if t - s.t_mode >= REBASE_S and arm_at_rest:
            return replace(s, mode='slow', t_mode=t, speed=SLOW, cmd='follow')
        return replace(s, cmd='hold')
    if s.mode == 'slow':
        return replace(s, cmd='follow')
    return replace(s, mode='run', cmd='follow', speed=1.0) if s.mode == 'run' else s
