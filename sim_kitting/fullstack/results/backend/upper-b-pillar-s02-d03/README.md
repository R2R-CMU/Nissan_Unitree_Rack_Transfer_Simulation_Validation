# Upper-rack B-pillar transfer, S02 to D03

The archived station run used the simulator-assisted Whole body controller. Its scene builds D03 for the requested B-pillar. The historical order, the replays, and the new runs use a right-handed G1 with normal part, rack, finger and floor contacts. The main onboard sensor qualification is a separate experiment.

## Original station order

[View the original order, logs and recordings on the team station](http://100.122.29.80:8770/history?run=303cba33da6f414a8476417ba30c8396)

The part reached the correctly fitted pocket at an angle. Its leading edge touched the left divider at 32.319 s and the opposite divider at 33.579 s. The index finger pressed the divider at 85.1 N while lowering. The part lost saddle support after 38.581 s and reached the floor at 39.141 s.

The inner pocket width measures 219 mm. At 32.259 s, the combined lateral span of the part and hand was 225.4 mm and the part was rotated 42.7° from the seating orientation. In the wrist RGB-D view at 31.998 s, the part fit measured 33.1° against 33.7° from the physics scorer. The optical reader lost its fit in some later frames. The supporting data and frames are under `original/`.

## Development film

[Watch the full 39.60 s side-by-side Blender replay](native/S02-D03-development-contact-blocked.mp4). The left panel shows both racks. The right panel follows the physical right hand. MuJoCo native integrated the recorded motion. The RTX 5090 produced the 990 synchronized frames per camera at 25 fps.

At seed 3, moving the target docking stance to +145 mm lateral and +25 mm forward seated the B-pillar on its saddles at 23.0 mm and 11.9° error. The previous stance left it at 23.1 mm and 35.6°, outside the angular tolerance. **Rack contact blocks use of this result as an industrial demonstration.** The filmed controller touched seven robot/fixture pairs. Peak force was 170.3 N at the right index and adjacent divider. Other stock moved at most 2.92 mm and neither hand touched a neighboring part. The matched seed-3 Warp trial dropped the part at 30.865 s.

## Reproduce a comparison

Run from the project root with the simulator dependencies and installed SONIC weights. Each command writes a new run, including the full joint state, motor commands and score. The native and 5090 physics environments used different code snapshots and physics backends. Their file fingerprints are alongside the results.

```sh
PYTHONPATH=. python sim_kitting/fullstack/results/backend/upper-b-pillar-s02-d03/scripts/run_upper_trial.py /tmp/upper-s02-d03-native-baseline --backend native --seed 3 --variant baseline
PYTHONPATH=. python sim_kitting/fullstack/results/backend/upper-b-pillar-s02-d03/scripts/run_upper_trial.py /tmp/upper-s02-d03-native-dock --backend native --seed 3 --variant dock
PYTHONPATH=. python sim_kitting/fullstack/results/backend/upper-b-pillar-s02-d03/scripts/run_upper_trial.py /tmp/upper-s02-d03-warp-dock --backend warp --seed 3 --variant dock
```

In `scripts/`, `r2r_upper_mouth.py` implements the camera gate. `r2r_upper_reobserve.py` adds two active inspection attempts and short encoder propagation after two consistent image fits. It invalidates propagation after 0.64 s or more than 0.085 rad of measured finger movement. Release requires a direct pose fit within 0.24 s. `r2r_upper_brake.py` implements the stance and hand-exit alternatives. The contact and geometric-envelope tools run on recorded trajectories for scoring only.

The pinned native baseline and filmed traces are in `native/3-baseline` and `native/3-dock`. CUDA scores, original recorded motor traces, optical events and phase histories are under `warp-pairs/`. A run that stops for help, loses its grip or reaches the experimental time limit contributes zero completed orders.

All ten fresh RTX 5090 Warp attempts on this route stopped before an unaided placement. At seed 3 the original stance dropped the part at 28.724 s, and the revised stance dropped it at 30.865 s. At seed 13 the original stance reached the 125.015 s experimental limit during insertion. The same-source camera and encoder recovery stopped with a dropped part at 38.242 s (seed 0) and 29.465 s (seed 13).
