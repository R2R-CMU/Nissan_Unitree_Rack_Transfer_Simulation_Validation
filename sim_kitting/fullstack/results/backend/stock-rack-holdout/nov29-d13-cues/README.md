# Why the G1 kept inserting after it dropped the D13 part

The 94-tag G1 lost the back-door finisher during insertion. Its fingers last touched the part at **28.099 s**. The part had fallen 30 mm without support by **28.199 s** and first hit the floor at **28.639 s**. The controller kept inserting until the 120.001 s timeout. The saved simulation shows no contact between that part and its destination fixture from 24.959 through 33.999 s. [D13 grasp view](http://100.122.29.80:8770/history?run=stock-tags94-ba-2826597556-head-rgbd-s10&camera=grip&time=26.8)

## What the robot could see

The last raw sighting of the requested part's serial occurred at 24.679 s, before insertion began. The serial appeared in **zero of 711** insertion exposures. Using only the robot's calibration and joint encoders, the estimated pinch point fell outside the image in all 711 exposures. Around the drop it projected to x = 858–870 and y = 378–387 in a 640 × 360 image. A passive wait could not distinguish the dropped part from one still in the hand. [D13 head camera](http://100.122.29.80:8770/history?run=stock-tags94-ba-2826597556-head-rgbd-s10&camera=policy-head&time=26.8)

| Comparison | Requested serial visible during insertion | Pinch point inside image | Physical outcome |
| --- | ---: | ---: | --- |
| D13, 94 tags | 0/711 | 0/711 | Dropped before the command to open |
| D02, 94 tags | 0/240 | 0/240 | Retained the part and stopped after losing rack localization |
| D06, 136 tags | 0/29 | 27/29 | Shelf supported the part after release, but placement angle was outside tolerance |
| D08, 94 tags | 24/27 | 12/27 | Completed the placement |

## What the finger motors indicated

The commanded joint positions, measured joint positions and speeds, and controller gains give an estimate of motor effort. In D13, median estimated thumb effort dropped from **0.372 to 0.064 Nm**. Opposing finger effort dropped from **0.434 to 0.108 Nm**. The nominal gap between the pads changed by only about 1 mm around the drop. The effort estimate uses the preceding motor command and the latest encoder sample. Values are the norms across the thumb's three motors and the four index/middle motors. The before and after windows are 27.399–28.039 s and 28.279–28.999 s.

We checked every archived work order for a sustained decrease in both groups **during insertion or lowering, before opening the hand**. The candidate rule used thumb effort below 0.12 Nm and opposing effort below 0.20 Nm for at least 250 ms. These thresholds came from the 94-tag D13 recording.

| Trial | First 30 mm unsupported descent | First eligible motor sample | Delay |
| --- | ---: | ---: | ---: |
| D05, 136 tags | 36.360 s | 36.520 s | 0.160 s |
| D13, 136 tags | 30.159 s | 30.359 s | 0.200 s |
| D13, 94 tags | 28.199 s | 28.519 s | 0.320 s |

Twelve of the 30 orders reached insertion. These three dropped during insertion or lowering. None of the other nine triggered before opening. The D08 success and the D06 supported but misaligned placement both produced low effort **after** opening. The separate verification of a released part remains necessary. Nine other drops in the 30-order block occurred in phases outside this rule. The two D13 variants also share the same robot and part starting poses.

For this D13 recording, a request to inspect the grasp could have been raised at 28.519 s, **91.482 s before timeout**. This is a retrospective estimate. A live controller could pause insertion and move its head or occupied hand to the established inspection pose. A clean view of the assigned serial away from the gripper and below the assigned shelf, for example, could support a drop declaration. If the camera cannot resolve the part, report an unverified grasp to the operator. Continuing safe movement, vision-based confirmation, and recovery require a new physical simulation run.

## Evidence

The observation pass read the archived head images and depth maps, nominal robot calibration and encoder bus. The contact pass independently read the saved physics states for scoring. Per-run hashes identify the source data. No new trial was run. [Seven detailed comparisons](metrics.json) · [All 30 encoder checks](all-30-effort.json) · [Trial results and recordings](../nov29-all-cell-tag-comparison/README.md)
