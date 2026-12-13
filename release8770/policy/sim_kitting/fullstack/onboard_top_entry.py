"""Lower insertion height for the top destination row.

The standard insertion carries the part 80 mm above its final height. On the
top row that asks the right hand to work about 0.57 m above the pelvis, beyond
the G1's reach from the docked stance; the final place height is reachable.
"""
# Clear the receiving saddle of each family (back door 33 mm, B-pillar 18 mm) by 12 mm or more.
# (stock-topdoor-fd / stock-topdoormix-fe) Back door raised from .048 to .078, the lift the other rows use. The
# .048 was set on the rack whose top row stood 58 mm higher. Measured on the 250 mm rack (mechanism/README.md,
# 2026-12-02): with .048 the back door reaches the front of the pocket's guide rails with its lowest point 26 mm
# BELOW the rail tops (middle and bottom rows: 5 mm above), in seated and failed runs alike, so whether it went in
# depended on where it met the rails. With .078 the hand works 28 mm lower than it already did on the old rack, and
# the part passes 31 mm under the pocket roof.
TOP_ROW_ENTRY_LIFT = {'lh_upper_b_pillar': .030, 'back_door_finisher': .078, 'upper_hatch_finisher': .050}


def enable_low_top_entry(policy):
    select = policy._select

    def choose():
        select()
        if policy.target_slot//5 == 0:
            policy.entry_lift = TOP_ROW_ENTRY_LIFT[policy.part_type]
    policy._select = choose
    if policy.target_slot//5 == 0:
        policy.entry_lift = TOP_ROW_ENTRY_LIFT[policy.part_type]
    return dict(top_row_entry_lift_m=TOP_ROW_ENTRY_LIFT, other_rows='unchanged')
