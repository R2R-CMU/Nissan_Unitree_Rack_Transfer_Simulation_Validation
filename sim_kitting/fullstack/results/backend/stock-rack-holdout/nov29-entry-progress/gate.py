"""Source-entry progress from the controller's own position estimate and command."""
from statistics import median


def blocked_entry(policy):
    if policy.phase != "enter" or policy.status != "running":
        policy.entry_progress_samples = []
        return None

    samples = getattr(policy, "entry_progress_samples", [])
    if samples and policy.clock - samples[-1][0] < .49:
        return None
    recent_fix = policy.clock - policy.nav.last_fix <= .4
    advancing = policy.cmd[0] >= .14
    samples.append((policy.clock, float(policy.pose_estimate[0]), bool(recent_fix and advancing)))
    samples = samples[-13:]
    policy.entry_progress_samples = samples
    if len(samples) < 13 or policy.stage_age < 8 or samples[-1][0] - samples[0][0] < 5.99:
        return None
    supported = sum(s[2] for s in samples)
    advance = median(s[1] for s in samples[-3:]) - median(s[1] for s in samples[:3])
    if supported >= 10 and advance < .018:
        return dict(t=round(policy.clock, 3), event="source_entry_no_progress",
                    observed_advance_mm=round(advance * 1000, 1),
                    window_seconds=round(samples[-1][0]-samples[0][0], 3),
                    driving_with_recent_fix=supported)
    return None
