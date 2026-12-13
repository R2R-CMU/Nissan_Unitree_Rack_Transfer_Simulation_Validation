# Rack-kitting simulation results

The code policy completed **88/90** nominal transfers, with 0/90 dropped parts and 1/90 jobs requesting an operator. Each part type ran 30 times. Treating the seeded jobs as independent gives a descriptive 95% Wilson interval of 92.3%–99.4% on nominal success. It covers the tested fixture and starting poses.

## Nissan’s five proposed measures

The November meeting specifies what to measure. The numerical pass criteria in the next table are the team’s December slide targets.

| Measure | Nominal jobs | Challenge jobs or scope |
|---|---|---|
| Dropped parts | 0/90 | 5/20 in the deliberately faulted cohort. Each job carries one part. |
| Human intervention | 1/90 requested help | 15/20 requested help on a faulted job. No person supplied assistance during the unattended bench run. |
| Task time | Median 27.22 s, P95 28.06 s on completed jobs | Simulated work-order start through return home, sampled every 0.02 s. Fixed phase durations account for repeat timing. |
| Training episodes by type | Default code: 0 human video, 0 teleoperation, 0 simulated training episodes. Taught finger closure: 1 human video, 0 teleoperation. | A separate calibrated human tabletop clip supplied a job and 27/27 synthetic videos decoded correctly. [Video experiment](../demonstrations/results/video_job_result.json) |
| Inference compute | Default supported rack motion: Darwin arm64 CPU, 0 model calls | Median 0.27 CPU seconds per simulated job. The optional walking controller uses a pretrained gait. NVIDIA RTX 5090 and Jetson AGX Orin hardware still need profiling. [CPU profile](results/compute.json) |

## December design requirements

| Requirement | Result | Evidence or next measurement |
|---|---|---|
| End-to-end task, ≥90% with a video-trained policy | Partial | One human grasp video supplied three finger-closure targets, completing 89/90 separate transfers. The arm path and task logic are still hand-authored. A full manipulation policy learned from Nissan footage remains open. [Taught-grasp results](../commissioning/results/taught_grasp.json) |
| Source pose, ≤20 mm and ≤10° on ≥90% | Met in simulation | 90/90 met both. P95 errors were 0.56 mm and 0.05°. |
| Grasp success, ≥90% | Met in simulation | 90/90 first attempts reached a confirmed grip and lifted the part ≥20 mm. |
| All parts placed within 50 mm | Missed | 89/90 released, stationary and touching the target shelf within 50 mm, with a completed work order. P95 final position error 18.74 mm. |
| Median cycle ≤1.5× human median | Open | 27.22 simulated s per successful transfer. To meet the ratio, the matched human median must be at least 18.15 s. Nissan still needs to measure it. |
| Respond to start and stop within 2 s on ≥90% | Met in simulation | 12/12 starts and 6/6 ordinary stops confirmed via loopback HTTP. |
| Detect 20/20 induced failures, ≤5% false alarms | Met in simulation | 20/20 challenge episodes had the right alarm and independent physical evidence. 0/90 nominal jobs raised an uncorroborated alarm; 1/90 raised any alarm. |
| Begin retry within 5 s of a failed grasp on ≥90% | Met in simulation | 10/10 failed-grasp episodes began retry within the time limit. 5/5 single misses recovered. Persistent misses allow one retry, then request help. |
| Correct status within 2 s on ≥90% | Met in simulation | 50/50 API observations across control transitions and observed autonomous endpoints. The test ends at the HTTP response; browser painting time is unmeasured. |
| ≥90% transfer success per required part type | Met in simulation | Air duct 30/30, A-pillar trim 30/30, Sill trim 28/30. One requested destination per transfer. |
| Halt all motion ≤0.5 s after every emergency stop | Missed | 8/12 whole-scene cases reached sustained rest. Robot joints were below threshold at 0.5 s in 12/12 replays; the free part can still move. 12/12 kept the stop latched. [Residual-motion traces](results/brake-diagnostics.json) |
| ≥1 full shift between failures | Missed in simulation | The industrial run logged 8.00 simulated hours out of an assumed 8 h shift and completed 885/913 orders with 28 incidents. Longest uninterrupted period: 33.4 min. Nissan shift length and wear remain open. [Shift trace](../commissioning/results/shift.json) |
| Non-expert adds a new part in <1 shift without code | Partial | The operator UI commissioned a fourth proxy and tested it on the industrial fixture. A timed non-expert study on a new Nissan part remains open. [UI check](../commissioning/results/industrial_new_part_ui.json) |
| One battery charge with only human oversight | Open | Battery power, thermal limits, balance and hardware runtime need measurement on the robot. |
| Added cameras, mounts and cables ≤2.0 kg | Open | The simulated rack sensors have no weighed robot-mounted camera, cabling or mounts. |
| One hand or gripper for ≥3 part types | Met in simulation | The same right Dex3 model and contact pads handled the three proxy parts. |
| Second robot, interface-only changes | Partial | An H1-2 arm and a simulated Dex3 flange adapter completed 25/27 transfers on the industrial carriage. Whole-body portability and hardware commissioning remain open. [H1-2 trials](../commissioning/results/h1_arm_port.json) |

## Through the rack opening

The complete part crossed the front of the source tote and the requested covered destination in 88/90 nominal jobs. The evaluator checks the body of the part against the width and height of each opening at 20 ms intervals and requires the trailing edge to clear the face before release.
Peak lift before full extraction was 41.7 mm. At release, the least insertion depth of any tested part’s trailing edge was 63.4 mm.

The fixture uses the tote and dunnage-rack references for its physical layout. Dimensions, workpiece shapes and contact materials are engineering assumptions. The active transfers use three compartments at one working height.

## Open-top tote variant

The robot must lift the entire part above the tote rim before pulling it across the solid front wall, then insert it through the covered destination. Independent successes: 90/90. Median cycle: 29.16 s. 20/20 challenge episodes produced a physically corroborated alarm. [Complete open-top results and traces](results/open_tote/summary.json)
The narrowest measured clearance over the front wall on a successful transfer was 12.0 mm. 9/12 moving emergency-stop trials reached sustained whole-scene rest within 0.5 s. [Open-top braking traces](results/open_tote/control.json)

## Walking during the loaded aisle transfer

Separately, 87/90 jobs completed with a free-base walking simulation driving the rack controller’s horizontal motion during the loaded carry. The walker reached 90/90 assigned waypoints and fell 0 times. Scoring also requires two steps from each foot, the correct slot, both aperture crossings and fingertip release. The walking world bears equivalent ballast; the rack world supplies vertical support and simulated part–hand contacts. [Current walking trials](results/walking/summary.json) · [Earlier walking trials](results/development/walking-01/summary.json)

## What the failures mean

| Deliberate fault | Detected with physical evidence | Completed without help | Requested an operator |
|---|---:|---:|---:|
| missed grasp | 5/5 | 5/5 | 0/5 |
| persistent miss | 5/5 | 0/5 | 5/5 |
| drop | 5/5 | 0/5 | 5/5 |
| misplacement | 5/5 | 0/5 | 5/5 |

Controller success status disagreed with the independent release/contact/position check on 1 of 110 trials. Trial IDs and synchronous contact observations are in the raw data.

In a separate stress test, 1/18 transfers completed with start offsets of 20 mm and 28 mm and angles of ±15°, ±30° and ±60°. The acceptance suite samples up to 12 mm and 18 mm of offset and ±8.6°. [Cases by angle](results/orientation-stress.json)

A 0.2 s timeout failed the transfer check. Scoring a completed job against the neighboring slot also failed. Disabling source observations produced an operator request before the first grasp. Feeding the observer an impossible route through the roof or through the solid tote wall also failed. [Covered-rack controls](results/negative-controls.json) · [Tote controls](results/open_tote/negative-controls.json)

## Test boundaries

Each nominal type covers all nine origin/destination pairs with randomized starting pose. Fixed simulated RGB-D sensing uses color features and known rack calibration. A motorized carriage represents movement between racks. Walking, balancing, uncontrolled lighting, occlusion and actual Nissan part geometry require separate tests.

Placement uses an independent target derived from the rack marker and shelf. The evaluator checks free-body motion, fingertip release and final target shelf contact. Emergency-stop tests check all joints and the free part. Rest means ≤1 mm/s and ≤0.01 rad/s, held for ≥0.2 s; simulated time keeps advancing while stopped.

Release **industrial-02** used MuJoCo 3.3.7 and Python 3.10.21. [Protocol](PROTOCOL.md) · [Machine-readable requirements](results/requirements.json) · [Summary and source hashes](results/summary.json) · [Per-job CSV](results/trials.csv) · [Raw trial events](results/summary-trials.jsonl) · [Physical braking traces](results/control.json) · [Operator interface observations](results/http.json) · [Team requirements, slide 4](https://docs.google.com/presentation/d/1gtRIofdPWwfYBMCiMwOYFFP9W3UkoIiIdXHnja5niCo/edit?slide=id.h28fea2cb583688ea_1_12)
