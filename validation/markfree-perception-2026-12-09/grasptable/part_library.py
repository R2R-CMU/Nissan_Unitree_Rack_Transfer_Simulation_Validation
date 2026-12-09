"""(stock-grasptable-gv) Per-part library: every constant the onboard pipeline needs about a part family, in one
place, so a new part is added by adding one entry (later: generated from its STL) instead of editing the controller.
Values are copied unchanged from stock-posture3-gh (behaviour-neutral; gated by exact sensor replay of recorded
orders). An unknown family raises instead of silently borrowing another part's grasp.

Fields
  grasp              'block_pinch' (closed posture HAND_ANGLES, pick = observed origin + rz(yaw) @ pick_offset) or
                     'flange' (closed posture hand_shut, pick = origin + R @ pick_offset, wrist = R @ wrist)
  hand_shut          closed finger posture (7 Dex3 joints) for 'flange'; None = physics.HAND_ANGLES
  pick_offset        grasp point in the part frame (m)
  wrist              wrist orientation in the part frame ('flange' only)
  finger_gain        finger PD stiffness multiplier (InspectionPolicy)
  dest_offset        (x, z) nominal placement offset in the destination rack frame (m)
  place_turn         extra rotation about z after the common roll at placement ('none' or 'rz(-pi/2)')
  place_bump_z       placement height correction after observation (m)
  top_row_entry_lift entry lift for the top destination row (m; low_top_entry)
"""
import numpy as np
from .compact_job import FLANGE_FINGERS, FLANGE_OFFSET, FLANGE_WRIST

BLOCK_PICK=np.array([.023,-.008,0.])
LIBRARY={
    'lh_upper_b_pillar':dict(grasp='block_pinch',hand_shut=None,pick_offset=BLOCK_PICK,wrist=None,finger_gain=1.6,
                             dest_offset=(0.,.072),place_turn='none',place_bump_z=.018,top_row_entry_lift=.030),
    'upper_hatch_finisher':dict(grasp='flange',hand_shut=FLANGE_FINGERS,pick_offset=FLANGE_OFFSET,wrist=FLANGE_WRIST,
                                finger_gain=1.5,dest_offset=(.036,.124),place_turn='rz(-pi/2)',place_bump_z=0.,
                                top_row_entry_lift=.050),
    'back_door_finisher':dict(grasp='block_pinch',hand_shut=None,pick_offset=BLOCK_PICK,wrist=None,finger_gain=1.6,
                              dest_offset=(0.,.077),place_turn='none',place_bump_z=0.,top_row_entry_lift=.078),
}

for _e in LIBRARY.values():   # library arrays are shared: make accidental in-place edits fail loudly
    for _k in ('hand_shut','pick_offset','wrist'):
        if isinstance(_e[_k],np.ndarray): _e[_k].setflags(write=False)

def entry(family):
    if family not in LIBRARY:
        raise KeyError(f'No part-library entry for {family!r}: add one (part_library.LIBRARY) before ordering it')
    return LIBRARY[family]
