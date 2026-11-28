# Can the G1 see the trim after grasp and release?

These are head RGB-D observations taken at 2 Hz on five earlier physical motions. All 387 camera poses were replayed twice on the RTX 5090. One version used the proxy parts’ original seven coloured marks. The second added five removable, individually coded labels on the handle and moulding of each part. The estimator read each label from the RGB image, checked its geometry against the requested workpiece number and used valid depth when available. Actual part and hand positions supplied evaluation after inference.

| Recorded order | Source shelf | Accurate estimates during pickup, original → printed | During carry and insertion | During opening and withdrawal |
|---|---|---:|---:|---:|
| S07, back-door trim | Middle | 22 → 22 of 22 | 61 → 62 of 81 | 10 → 10 of 10 |
| S08, B-pillar trim | Middle | 22 → 22 of 22 | 31 → 33 of 42 | 7 → 8 of 9 |
| S09, hatch trim | Middle | 22 → 22 of 22 | 26 → 27 of 44 | 0 → 4 of 9 |
| S03, hatch trim | Top | 2 → 4 of 23 | 15 → 16 of 24 | Did not reach the destination |
| S11, B-pillar trim | Bottom | 15 → 23 of 34 | 4 → 4 of 45 | Did not reach the destination |

“Accurate” means the estimate was within 15 mm and 15° of the physical workpiece pose, a diagnostic tolerance for this study. Adding the labels produced 266 estimates, including 257 accurate poses and nine outside tolerance. The original marks yielded 244 estimates, including 237 accurate poses. Among the emitted estimates, the closest simulated workpiece was the ordered part in every case. These sampled images share trajectories and cannot establish a per-transfer success rate. Physically adding any of the labels to Nissan parts would require agreement on placement and handling.

**After the hand opens.** The destination rack and fingers can hide the stock for the whole insertion. On S09 the head first saw the deposited trim after the hand withdrew. Five of six frames produced estimates, four within tolerance. The part disappeared again in the final frame. On S07 all seven withdrawal frames gave accurate poses and on S08 five of six did. A short sequence of fresh, consistent post-release measurements gives a more usable check than one terminal frame.

**At the source.** On the top shelf the trim was visible in all 14 carry frames after extraction. On the bottom shelf it was visible in four of the six initial retry-backout frames, then absent for every sampled lift and carry frame. In the second grasp, the 5090 contact audit found the B-pillar held between the thumb and fingers. The optical centre of the part fell 23–32° below the camera axis during lift and extraction, outside the fixed vertical half-view of 21°. Later, the fingers covered the printed code used for tracking. This case needs an active viewpoint change.

## Two changes tested on the bottom shelf

A recovery estimator accepted a wider range of part orientations only when it measured at least three distinct coloured landmarks with depth within 8 cm of the encoded palm. With this change, the bottom B-pillar produced 32 accurate carry/insertion poses out of 45, up from 4. All additional 28 estimates were within tolerance. Across the 387 original images, each label configuration gained 28 estimates, with zero new wrong-workpiece associations or out-of-tolerance estimates. A geometric fit near the fingers can also see an item resting on a shelf. Assess grip separately through a change of position after lifting and sustained finger contact.

A second experiment branched the earlier S11 trajectory at 21.70 and 22.10 seconds. With the part already physically held, MuJoCo Warp ran 0.72 more seconds on the RTX 5090 per branch. The robot followed the recorded motor and encoder trajectory with one added waist command. Both the base and workpiece remained free. The rehearsal used the same wide-angle recovery detector in each branch. These short branches test visibility during a lift.

| Forward waist pitch | Accurate head observations at 21.70 s | At 22.10 s |
|---|---:|---:|
| Hold posture | 0 of 8 | 0 of 8 |
| 10° | 4 of 8 | 0 of 8 |
| 15° | 5 of 8 | 4 of 8 |
| 20° | 5 of 8 | 1 of 8 |

Each motion ramped up over 0.38 seconds. All 15° and hold samples showed the part touching the thumb and at least one opposing finger, and the pelvis stayed upright. Two initial instants from the same grasp establish a candidate motion for the full controller. The JSON files contain every measured frame. The red circles in the contact sheet show the true projected part centre for illustration only.

[Five-trajectory comparison](summary.json) · [With wider-angle depth reacquisition](reacquisition/summary.json) · [Warp hold and 10° branches](active-control-warp.json) · [Warp 15° and 20° branches](alternative-warp.json) · [Head-camera contact sheet](s11-held-visibility.jpg)
