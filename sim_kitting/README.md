# Reel to Real · Factory kitting simulator

## Onboard camera trials for Nissan

Choose **New order**, a camera setup and **Full rack** to run the 15-part job on the team RTX 5090. Under **Results**, use **Compare sensors** for matched runs and **Part results** for each source and destination. The station reports both physical placement and completion without operator help. [Open the team station on Tailscale](http://100.122.29.80:8770/onboard#order).

For a complete B-pillar transfer, switch between **Controller head camera** and **Hand close-up**. The G1 used its head RGB-D camera, joint encoders and pelvis IMU. The two racks, grasp features, inspection markers and trim geometry are simulated fixtures. [Watch S08 to D08](http://100.122.29.80:8770/onboard?trial=inspection-first-head-depth-s08&camera=grip).

For the all-cell sensor comparison, the upper-hatch transfer and the limits of each result, see the [onboard camera trial results](fullstack/results/onboard/README.md).

On the original rack, the G1 seated 2 of 30 parts unaided across two sets of starting poses. Both were B-pillar trims. The second set includes all 15 cells and eight camera views per run. [Read the scorecard and watch the trials](fullstack/results/backend/stock-rack-holdout/nov29-full-rack/README.md).

On the same 15 starting poses, the G1 seated 2/15 parts with 136 printed tags and 1/15 with 94. Both layouts completed D08, in 37.88 and 37.76 seconds respectively. [Compare each route and camera on the team station](http://100.122.29.80:8770/onboard#tag-layouts) · [Paired results and trial logs](fullstack/results/backend/stock-rack-holdout/nov29-all-cell-tag-comparison/README.md).

Find past trials by date and camera in the [GitHub recording catalog](https://github.com/R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation/tree/codex/recordings/validation/recordings). Each entry identifies the original video inside its download. The [validation archive](https://github.com/R2R-CMU/Nissan_Unitree_Rack_Transfer_Simulation_Validation/tree/codex/validation-logs/validation/station-5090) holds the corresponding station logs and scores.

## Earlier simulator-assisted whole-body trials

**[Open the whole-body Operator station](http://127.0.0.1:8765/whole-body#operator)** or use **Open Simulator.command**. In the whole-body experiments, the feet, arms and freely moving parts share one physics scene. See the [whole-body guide](fullstack/README.md), [rack-to-rack evidence](fullstack/RESULTS.md) and [Blender recording](media/rack-order.mp4).

These earlier trials used simulated rack-relative sensing and contact information in the control loop. The live result records whether the released part stayed in D8. The [68-second review film](media/engineering-review.mp4) shows the right hand carrying each trim and identifies the run that produced each shot. The [full mixed order](http://100.122.29.80:8770/whole-body?run=mixed-warp&camera=grip#operator) includes all seven camera angles.

Across 20 uninterrupted 15-part GPU orders, none filled the rack. The best mixed order placed two parts before the third fell. For measured drop rates, interventions and cycle times, see the [Nissan scorecard](fullstack/NISSAN-KPIS.md) or the [live cell-by-cell results](http://100.122.29.80:8770/whole-body?panel=coverage#developer).

## Earlier supported-base experiments

The following controls and scores refer to the separate [bench console](http://127.0.0.1:8765/bench#operator).

Use the team's **Robot Line Assistant** to send a Unitree G1 to the supply cart, pick a part with its Dex3 hand, carry it across the aisle and insert it into a requested slot on the sequencing rack. The operator sees the live MuJoCo cameras, the physical stock remaining at both stations and any reason the robot stopped.

**Open `Open Simulator.command` on macOS**, or run it in a terminal on Linux. First launch installs the pinned dependencies and opens [the local operator console](http://127.0.0.1:8765/bench#operator). It requires Python 3.10–3.12 or `uv`. The pack includes the robot model, demonstrated recipes, offline models and test results. After setup, the simulator runs locally. Close the terminal or press Ctrl+C to stop it.

## Try an order

1. In **Operator**, choose **Load three-part example** and press **START**. The order comes from three demonstration clips. Watch the G1 pull a part out of the source rack, clear its dividers, carry it, then insert it before opening the hand. The other parts stay at their physical rack locations across the kit.
2. Choose **Walking-assisted** under **Aisle carry** before starting a new kit to watch the separately simulated G1 gait drive the loaded carry. For the supported-base benchmark, keep **Supported base** selected. Switch from **Factory aisle** to the source, hand or destination camera for a closer view. Pause and resume during carry. Use **Manager** to see which move ran, its cycle time and whether the operator was called.
3. Try one missed grasp, a persistent miss, a dropped part or a wrong slot using **Test condition**. The program checks contacts again after a miss. An unrecoverable failure hands the job back to the operator. The emergency-stop control operates on the simulator.
4. In **Manager**, add a compatible part to the catalog by entering its shape family, dimensions, mass and color. Select it in the order builder. The shared grasp feature and rack openings bound the shapes this experiment can handle.

Use the **Station** selector in Operator to switch between source fixtures when the line is idle. In **industrial**, a front-loaded returnable cart has partitions and an overhead rail. The robot pulls the workpiece back through the mouth. In **open_tote**, four solid walls surround the source. The robot tips its wrist and lifts the complete part above the rim before it travels sideways. Both deliver to a covered sequencing rack 2.02 m from the source center. The original open bench is available as `bench` for comparison. To open a separate open-tote session from the project root:

```sh
sim_kitting/.venv/bin/python -m sim_kitting.launcher --port 8766 --workcell open_tote --state-dir ~/.local/state/r2r-open-tote
```

For a larger part resembling the broad panel in the Atlas reference, select **Ribbed cover**. The modeled cover is 244 mm wide, 185 mm deep and 92 mm high, with an assumed mass of 145 g. It is a clearance stress test. The separate evidence file flags every trial that brushed a divider, even when its final position was accurate. [Cover trials](physics/verification/ribbed-cover-trials.csv) · [Cover transfer recording](media/ribbed-cover-transfer.mp4)

## What was measured

The supported-base G1 completed 88 of 90 clean transfers from the front-access cart and 90 of 90 from the top-loading tote. Walking-assisted carry completed 87 of 90 front-access jobs under the same clearance checks. In the eight-hour front-cart duty test, 885 of 913 orders completed and 28 needed modeled assistance.

Start with [the acceptance results](evaluation/RESULTS.md). Each outcome can be traced to a trial seed and physical evidence. [The protocol](evaluation/PROTOCOL.md) lists denominators, expected outcomes and the distinction between observed task success and passing cleanly through a rack opening. The shift test, material extremes, human-video grip and second robot use separate trials.

| Evidence | What it measures |
|---|---|
| [Factory rack trials](evaluation/results/summary.json) | Three part types, randomized initial poses, all nine slot pairs, independent checks on contact, release, aperture crossing and placement. Separate challenge cases induce real faults. |
| [Eight-hour duty test](commissioning/results/shift.json) | One simulated line with the robot's position, velocity and drive commands carried between orders. The operator-assistance counter and downtime assumptions are explicit. |
| [Material sensitivity](commissioning/results/material_sweep.json) | 180 additional transfers spanning 0.08–2.0 kg and three assumed friction levels. These conditions exceed the nominal test envelope. |
| [Video-to-order tests](demonstrations/results/video_job_result.json) | All 27 fixture color/source/destination combinations, a deliberately unfinished transfer, a destination change and a real tabletop-video recipe replayed in physics. |
| [Human-taught grip](commissioning/results/taught_grasp.json) | A separate set of rack jobs using three finger-closure commands derived from one human video. |
| [Walking-assisted rack transfers](evaluation/results/walking/summary.json) | A free-base walker drives the loaded aisle crossing. Independent observers check foot contacts, part drops, rack passages and final placement. [Walking-assisted operator replay](media/walking-carry.mp4) |
| [Second robot arm](commissioning/results/h1_arm_port.json) · [walking study](commissioning/results/biped.json) | An H1-2 arm and a Dex3 on the same supported workcell, plus a separate free-base G1 test walking to the other station and back on its feet. |
| [Browser commissioning](commissioning/results/industrial_new_part_ui.json) | Operator commands, a complete three-part kit, a fourth compatible part entered through the manager form, history after restart and a small-screen check. |

**What the model represents.** The main rack qualification uses a supported G1 base with driven aisle and docking motion. In walking-assisted mode the measured pelvis movement of a separate free-base G1 drives the loaded carry. The walking model bears equivalent ballast. The manipulation model keeps the actual free workpiece between the Dex3 fingers. The walking model drives the manipulation model. Forces on the Dex3 hand do not feed back into the walking model. Its right arm and Dex3 fingers move under joint limits and make physical contact with a free rigid workpiece. Camera models use calibrated views and visible colored markers. The simulation uses assumed automotive-part shapes, locked cart positions and rigid dunnage. Factory dimensions, real part flexibility, uncontrolled lighting, unmarked parts, autonomous cart traffic, battery life, edge-device compute and Nissan's human cycle time require further evidence. The project's numeric acceptance targets and Nissan's five proposed KPI definitions have separate status in the report.

## Teach from a video

For a fixed camera, mark six non-overlapping rack-slot rectangles in normalized image coordinates and define a color range for each part. Record one move per clip, with the part visible in its source at the start and at the destination at the end. The compiler reads the images to infer the part and slot pair. The generated recipe can be imported in Operator. Example from the project root:

```sh
sim_kitting/.venv/bin/python -m sim_kitting.demonstrations.compile_video \
  sim_kitting/demonstrations/examples/air_duct.mp4 \
  --calibration sim_kitting/demonstrations/examples/fixture_camera.json \
  --source-kind synthetic_fixture --output /tmp/air-duct-job.json
```

For the separate grasp-posture experiment, an offline hand tracker reads 21 landmarks per detected hand. The thumb, index and middle fingers determine the relative close targets for the Dex3. The saved profile records the input hash, observed frames, fitted values and commissioning bounds. To teach a compatible new posture, use `python -m sim_kitting.demonstrations.video_grip VIDEO --window START_SECONDS END_SECONDS --out grip.json` with a clear view of the right hand. Arm trajectories, insertion, recovery and the runtime decisions remain code. The console's video-derived grip uses the bundled profile.

## Reproduce the experiments

From the project root, use the Python installed by the launcher.

```sh
sim_kitting/.venv/bin/python sim_kitting/evaluation/evaluate.py --help
sim_kitting/.venv/bin/python -m sim_kitting.demonstrations.verify
sim_kitting/.venv/bin/python -m sim_kitting.commissioning.taught_trials
sim_kitting/.venv/bin/python -m sim_kitting.commissioning.robustness shift --hours 8
sim_kitting/.venv/bin/python -m sim_kitting.commissioning.robustness materials
sim_kitting/.venv/bin/python -m sim_kitting.commissioning.h1_port
sim_kitting/.venv/bin/python -m sim_kitting.locomotion.aisle
```

[Workcell geometry and sensor positions](physics/CELL.md) documents what is modeled and how each version measures the part. [The operator guide](operator_ui/README.md) covers the controls, local history directory and browser test. [Design references and model attribution](REFERENCES.md) explain how SimEX, GaP, ASPIRE, RPG and RoboSimStudio informed this implementation. [Watch the front-access transfer](media/rack-transfer.mp4), [the open-tote transfer](media/open-tote-transfer.mp4) or [the operator running a kit](media/operator.mp4).
