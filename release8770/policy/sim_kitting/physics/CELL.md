# Factory cell geometry and sensing

The G1 uses Unitree's joint axes, joint limits, link inertias and joint force limits for its right arm and Dex3 hand. Three fingertip collision pads make and break contact with the workpiece. Gravity, friction, impacts and the shelf determine the workpiece trajectory after release. Every stocked part remains a free rigid body, including parts in neighboring slots. The model advances in 4 ms steps.

Two powered slides move the station-relative base in the supported workflows. One follows the aisle, the other docks at a rack face. These workflows evaluate the arm and hand with the pelvis supported. The separate walking evaluation measures the locomotion integration.

## Fixtures

| Dimension | Front-loading workstation | Open-tote workstation |
| --- | --- | --- |
| Distance between station centers | 2.02 m | 2.02 m |
| Source compartments | Three on 310 mm centers, each with a front lip, guides and protective upper rail | Three on 310 mm centers, open from above with solid 110 mm walls |
| Clear source opening | 302 mm wide, 169 mm high above lip | 302 mm wide, 396 mm deep at top |
| Target | Three service bays on a covered, three-tier sequencing rack | Same rack |
| Shelf surface | 873 mm above the floor | 873 mm above the floor |
| Pull/push axis | Negative X out of either rack, positive X into the target | Positive Z out of tote, positive X into target |

The supported front-loading program separates the 39 mm unseating motion from the horizontal withdrawal. The tote program raises the hand by 183 mm, then backs away from the tote before carrying the load across the aisle. The robot inspects the grasped part before lining up with the target slot. The source and destination are proxy fixtures sized to the modeled workpieces.

## What the program measures

- Front-source and target cameras cast pinhole rays through the selected opening. The bearing and depth of the two colored marks on the grasp boss give an estimated center and yaw.
- The tote camera and the in-hand inspection camera measure three keyed markers on the shell. A rigid transform fitted to their measured centers gives the part orientation in three dimensions. The program uses that orientation to compensate for movement inside the hand.
- Joint encoders give the wrist pose. Contacts on the thumb and an opposing finger establish grip. A failed close command triggers another observation and one retry. Lost contact in transit routes the order to the operator.
- At the destination, two consistent camera readings below the 50 mm error limit confirm placement. The evaluator separately reads free-body pose, contact pairs, open-gripper state and aperture crossings. A placement can pass the controller's test and still fail the physical audit if the shell brushed a divider.
- The optional larger cover has a measured 244 × 185 × 92 mm collision envelope and 145 g assigned mass. The independent cover audit reports source-divider contact for each failed passage. See [cover trials](verification/ribbed-cover-trials.csv).

The local cameras use clean, color-coded calibration markers and MuJoCo ray depths. Factory lighting, marker-free perception, flexible trim, production tolerances, calibrated friction and real braking hardware remain commissioning inputs. The case dimensions and masses are engineering proxies for the demonstration.
