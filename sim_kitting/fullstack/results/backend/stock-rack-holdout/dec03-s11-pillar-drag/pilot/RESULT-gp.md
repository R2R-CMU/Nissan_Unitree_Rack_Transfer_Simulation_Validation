# Pilot result: `stock-framereset-gp` v adopted `stock-posture3-gh`, S11 single transfers, seeds 411-422 (2026-12-03 22:08 EST)

**Verdict: FAILED, not adopted.** Criteria per `PROTOCOL.md` (Amendments 1-2):

| | control gh | candidate gp | bar | met |
|---|---|---|---|---|
| 1. rotation in hand > 45 deg (last trace sample) | 10 of 12 | 8 of 12 | <= 2 and 3 fewer | no |
| 2. placed unaided | 2 of 12 | 2 of 12 | >= control + 3 | no |
| 3. reset logged at carry start; no new stop type | - | reset in 12 of 12; new stops: insert_not_completed (413), placement_unverified_by_camera (417) | | no |
| Mechanistic: max pelvis travel toward the rack, first 6 s of carry | median +98 mm (66..156) | median +170 mm (14..212) | | worse |
| Pillar's deepest point into the rack, first 6 s | median +68 mm | median +82 mm | | |

Criterion 4 not evaluated (1-2 fail). GPU physics is not bit-reproducible; seeds fix the scenario only.

Reading: the velocity-filter spike at the frame change is real (`../mechanism/flip.txt`) but is not what pushes
the robot into the supply rack: without it the pelvis travelled further toward the rack, not less. Per the
pre-committed follow-up, the next single factor is direction-preserving speed scaling on the loaded departure
leg (review finding 4: the navigator clips body x and y separately, which tilts the walking direction into the
rack while the robot turns). Files: `depth_pilot.py`, `depth-control.txt`, `depth-candidate.txt`,
`rotation-candidate.txt`, `../mechanism/control-411-422-rotation.txt`.
