def insertion_clearance(job, age):
    """Center a held pillar in the rack frame before walking it through the dividers."""
    if (getattr(job, 'pose_anchor', None) is None or not hasattr(job, 'odometry')
            or job.part_type != 'lh_upper_b_pillar'):
        return age, None
    if getattr(job, 'clearance_phase_start', None) != job.phase_start:
        job.clearance_phase_start = job.phase_start
        job.clearance_time = 0.
        job.clearance_clock = job.clock
        job.clearance_hold = False
        job.clearance_bias = 0.
        job.clearance_hold_age = 0.
    dt = float(np.clip(job.clock - job.clearance_clock, 0., .04))
    job.clearance_clock = job.clock
    center = job.dest[1]
    wrist = job.data.site('grasp_center')
    held = wrist.xpos + wrist.xmat.reshape(3, 3) @ job.pose_anchor[0]
    offset = job._in_map(held)[1] - center
    middle = job._in_map(job.data.body('right_hand_middle_1_link').xpos)[1] - center
    clearance = .1125 - abs(middle)  # 225 mm surveyed pocket pitch from drawing.
    if not job.clearance_hold and (abs(offset) > .035 or clearance < .045):
        job.clearance_hold = True
        job.clearance_hold_age = 0.
        job.clearance_hold_x = float(job._in_map(job.odometry.pos)[0])
        job.events.append(dict(t=round(job.clock, 3), event='hold_forward_to_center_part',
                               lateral_error_mm=round(offset*1000), finger_clearance_mm=round(clearance*1000)))
    if job.clearance_hold:
        job.clearance_hold_age += dt
        if abs(offset) < .022 and clearance > .053:
            job.clearance_hold = False
            job.events.append(dict(t=round(job.clock, 3), event='clear_to_advance',
                                   lateral_error_mm=round(offset*1000)))
        else:
            # Move the feet laterally so the loaded arm can reach the original
            # seating target. Leave the final part position and wrist goal alone.
            signed = offset if abs(offset) > .022 else middle
            job.clearance_bias = float(np.clip(job.clearance_bias - dt*np.clip(1.1*signed,-.055,.055),-.095,.095))
            new_offset = .145 + .005*round(job.clearance_bias/.005)
            if abs(getattr(job, 'target_dock_lateral', .145) - new_offset) > .001:
                job.target_dock_lateral = new_offset
                job.nav.route = []
            return job.clearance_time, job.clearance_hold_x
    job.clearance_time += dt
    return job.clearance_time, None
