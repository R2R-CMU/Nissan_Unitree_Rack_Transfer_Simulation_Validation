# Run a rack order on the G1

## Onboard sensor experiments

From the team Tailscale network, open [New order](http://100.122.29.80:8770/onboard#order), choose the robot’s cameras, and start a 15-part shipment or one transfer. The seed sets the initial poses. The live camera menu opens on the latest image the controller received. Choose a spectator camera to see the hand, follow the G1 or watch either rack. Each viewer controls their own angle.

[Results](http://100.122.29.80:8770/onboard#developer) lists every requested transfer. A part can be seated in the correct pocket and still need human confirmation. **Compare sensors** matches identical seeds, orders and controller revisions across the setups in that experiment. Paired cycle times include transfers every participating setup completed unaided. **Repeat this setup** copies the recorded workcell, cameras, source and seed into a new order. Press **Start on the 5090** to run it.

Each completed camera export includes seven synchronized views of the physics trace. The camera menu also offers the original head and wrist inputs when the run captured them. Open **Inspect parts → Run timeline** and select a time to see what the controller was doing in that frame.

## Simulator-assisted orders

Open **Open Simulator.command** in the parent folder. In **Operator**, choose three, nine, or fifteen parts and press **Start rack order**. Choose **1 part** to pick a supplier cell and an assembly cell yourself. The S and D numbers match the five columns and three rows on each physical rack. To enter a written order, type “Move S8 to D8” or “Move five of each”, select **Use this order**, and then press **Start rack order**. The G1 grasps with its right Dex3. Operator jobs enable physical forearm, hand, and torso collisions. Pause freezes simulation time and Resume continues the same order. Cancel ends that trial. Starting an order loads a fresh shipment.

The team can start, pause, resume and cancel shared simulation orders on the [5090 workstation](http://100.122.29.80:8770/). The [local station](http://127.0.0.1:8770/whole-body#operator) mirrors the same order. Every viewer can independently select a camera. The head camera follows the G1 optical mount. Docking uses a separate, level camera for AprilTags. The follow camera turns with the pelvis. The right-hand close-up follows the working hand and shows the part when the robot lets go. Camera frames come from the workstation. The browser receives them as images while physics continues stepping.

[Watch the successful B-pillar pickup and release](http://100.122.29.80:8770/?run=accepted&camera=grip#operator). Seven synchronized recordings cover each archived order from the first to the last physics step. Switching angles keeps the same time and playback state. Each recording shows the number of accepted placements. A failed order ends at the actual stop. Two inventories show which physical shelves support each part. A carried part can be absent from both racks. Acceptance checks the grip, loaded walk, release, final slot position, orientation, support and rest speed.

**Developer** shares the operator's session. It shows the detected AprilTags in the onboard camera, route and estimated base pose, active gait, right-hand operation, finger contacts, simulated time and GPU step count. Controls overlap in time. For example, while the right hand holds a part, the navigation controller commands travel and the gait controller drives the legs. Physics and gait settings apply to the next work order. [Developer](http://127.0.0.1:8765/whole-body#developer) · [Experiment results](RESULTS.md)

[Watch the short engineering review](http://100.122.29.80:8770/media/engineering-review.mp4) · [Review Nissan’s five KPIs](http://100.122.29.80:8770/whole-body?panel=kpis#developer) · [Explore results by rack cell](http://100.122.29.80:8770/whole-body?panel=coverage#developer) · [Read the test conditions and results](NISSAN-KPIS.md) · [Watch the continuous mixed Warp order](http://100.122.29.80:8770/whole-body?run=mixed-warp&camera=grip#operator)

## Workcell and physical assumptions

Nissan shipped five left upper B-pillar trims, five upper hatch finishers and five back-door finisher assemblies. Every order starts with fifteen separately simulated workpieces in the supplier rack and fifteen empty receiving cells. The source has wide, low pockets for flat trim. Around the corner, a wheeled sequencing dolly has taller, narrower pockets with guides to hold trim on edge. The two rack faces meet at 90°. The G1 turns in the shared aisle, rolls the workpiece approximately 90° using its right arm, and releases it into the named pocket. All thirty openings are individually addressable, including the top and bottom rows. The assumed source shelf heights from the floor are 0.679, 0.873 and 1.067 m. Destination heights are 0.565, 0.873 and 1.181 m.

The three workpiece shapes approximate the shipment photo. They weigh 94, 85 and 99 grams in the simulator, respectively. Each has a common grasp feature and colored inspection marks. A handling insert, where tested, is a tooling change and must be identified in that run's evidence. Nissan has not supplied scale, material properties, rack tolerances, human timing or numeric KPI thresholds. Those measurements matter for the grip and insertion tests. [Stock close-up](../media/rack-stock.jpg) · [Part definitions](nissan_parts.py)

The map contains surveyed fixed carts. A* routes the G1 through the corner between the two racks. The controller backs out if its footprint drifts inside the map clearance margin. Actual RGB detections of printed AprilTag 36h11 markers correct its estimate from its feet and IMU. The default control loop uses deterministic manipulation code, color and depth measurements from simulated rays, arm inverse kinematics, contact checks and motor torques. Locomotion experiments use NVIDIA SONIC, the Unitree gait policy, or SONIC for loaded travel with Unitree docking. Developer settings identify which controller drives the legs. One robot, the whole stock, gravity and contacts share the same simulated world throughout an order. Blender reads the recorded body poses and uses them for all its shots. [NVIDIA SONIC](https://github.com/NVlabs/GR00T-WholeBodyControl) · [ABC simulation and rendering](https://abc.bot/) · [Boston Dynamics factory reference](https://bostondynamics.com/video/pick-carry-place-repeat/)

The live S08 → D08 example uses modeled depth views and visible marks on the grasp flange. The [recorded full transfer](http://100.122.29.80:8770/?run=accepted&camera=grip#operator) and [Blender presentation film](http://100.122.29.80:8770/media/hand-proof.mp4) document an earlier passing run. When opening the hand, it now holds position, raises the open fingers clear of the moulding, and withdraws. With the same robot start and six matched stock poses, that change improved accepted placements from three to five. One trim tipped over inside the correct pocket. [Matched withdrawal results](results/workstation-v4-clearance/cohort.json)

For an upper hatch finisher, select **1 part**, **Upper hatch finisher**, **S9** and **D9**. This setup adds a shaped insert that supports the narrow end of the trim. One physical run carried the hatch 1.94 m and seated it 23 mm from target. Other runs lost the grip or left the hatch tilted. The [seven-camera hatch recording](http://100.122.29.80:8770/whole-body?run=hatch&camera=grip#operator) shows the successful transfer. The [three-part recording](http://100.122.29.80:8770/whole-body?run=three-family&camera=grip#operator) uses native MuJoCo on the CPU. Continuous fifteen-part GPU orders are still in testing. [Qualification results](RESULTS.md)

Select **Back-door finisher · prototype tooling** for the S07 to D07 experiment. The model has a 3 mm thumb cover and retreats farther before turning with the trim. The first accepted placement settled 9 mm from target, with shelf contact during withdrawal. Another starting pose failed at the pick. The factory geometry and clearances still need measurement.

After a slip at the turn, the G1’s position estimate from its feet can drift far enough that it rejects an accurate camera reading. The controller now replans when two recent AprilTag readings agree on the new position. Replaying a failed hatch run reduced the final position error from 403 mm to 10 mm. This replay checks localization only. [Recorded sensor measurements](results/compact-ui/hatch-shared-s09/docking-replay.json)

The three-, nine- and fifteen-part work orders use the same fixed receiver setup: three part-specific inserts with general guides in the other twelve pockets. These trials use head and wrist RGB-D images for manipulation. The hatch release check requests an operator if the sensors cannot verify seating. A request for help still counts against autonomous completion. The independent mounted-camera trials use only pixels and depth from the head and wrist camera housings. Those trials placed the B-pillar at two starting poses, then lost the hatch on release. Moving this system to a physical G1 requires confirming camera coverage and checking the actual Nissan fixtures, geometry, friction and part mass. [Mounted-camera measurements](results/compact-native-runs/mounted-top-true-3/summary.json)

## Run from the terminal

Run the commands below from the project root. The launcher needs Python or uv. First setup downloads the Python dependencies and licensed NVIDIA model files. The team RTX 5090 runs MuJoCo Warp, the live cameras and the full-run recordings. Live external cameras draw Blender scene geometry in an NVIDIA viewport. The two optical views come from MuJoCo. A separate Blender EEVEE render is available for presentation. The laptop relays commands, images and measurements to the two browser tabs. On a computer without a configured GPU worker, the browser can play the recorded experiment. CPU MuJoCo is available separately for scientific comparisons. The Developer tab identifies the engine used by each run. Its experimental **15-cell workcell** memory setting reserves fewer GPU solver rows for this fixed rack layout. It stops a trial if its storage is exhausted. The standard allocation is the default. [Measured playback and physics speeds](results/backend/live-scheduling/README.md)

```sh
"sim_kitting/Open Simulator.command" --no-browser
```

On an NVIDIA Linux workstation, the following runs the same stocked physical workcell without the browser and writes the result, original scene and recorded trajectory into a new directory. A completed or failed order produces evidence. The program refuses to overwrite an existing result.

```sh
uv venv --python 3.12 sim_kitting/fullstack/.factory-warp-env
uv pip install --python sim_kitting/fullstack/.factory-warp-env/bin/python -r sim_kitting/fullstack/warp4-requirements.txt
sim_kitting/fullstack/.factory-warp-env/bin/python -m sim_kitting.fullstack.configure
MUJOCO_GL=egl sim_kitting/fullstack/.factory-warp-env/bin/python -m sim_kitting.fullstack.warp_batch --layout compact --device cuda:0 --device-torques --arm-body-contact --physics-profile sleep-250hz --gait sonic-aisle --units-per-family 5 --count 15 --seed 0 --out runs/shipment-15
```

Use **--gait unitree** or **--gait sonic** for gait comparisons. CPU comparisons use **--device native** without **--device-torques**. Each order keeps both the physical and recurrent gait state through successive picks. A seed varies the initial part poses. Different seeds and solver versions can yield different contact outcomes.

For a separate team worker, put the project and the listed packages on the GPU machine with its Python executable at **venv/bin/python** inside the remote project. Run **sim_kitting.fullstack.configure** with that interpreter. From the console host, set **R2R_WARP_SSH** to the SSH host alias, **R2R_WARP_PROJECT** to that project's absolute path, and **R2R_WARP_SONIC=1** after installing the verified policies there. Local CUDA instead uses **R2R_WARP_PYTHON**. **R2R_GPU_BLENDER_PYTHON** is the absolute path to the Blender interpreter on the GPU worker. Set **R2R_RENDER_DEVICE** to its NVIDIA GPU name (the default is **RTX 5090**). Both the live camera and the MP4 renderer require that actual Cycles GPU. The launcher can also read these values from the local file **~/.local/state/r2r-kitting/whole-body-worker.json**. SSH uses the workstation's existing login. The downloadable archive contains no team credentials.

The GPU worker keeps the original experiment under **.operator-runs/JOB_ID** in its private project directory. The default local run archive is **~/.local/state/r2r-kitting/whole-body**. Within each finished job, **summary.json** holds checks and events, **scene.xml** holds its geometry and **trajectory.npz** holds simulation times, joint positions, torque commands, active workpiece and cell IDs. **film.render.json** identifies the frames used in the replay. [Blender rendering instructions](blender.md) · [Control and simulator research references](../REFERENCES.md)


## Team station

On the GPU workstation, set `R2R_WARP_PYTHON` to the factory environment's Python, `R2R_GPU_BLENDER_PYTHON` to the Blender environment's Python, and `R2R_WORKCELL_STEP_MS=4`. Start the shared console on its Tailscale address:

```sh
MUJOCO_GL=egl python -m sim_kitting.operator_ui.server --team-bind "$(tailscale ip -4)" --port 8770
```

Team members open that address on the tailnet. One shared controller owns the robot. Each browser chooses its own camera. The normal local launcher can also mirror this console when `R2R_TEAM_STATION` is set to its HTTP URL. The deployed service is `r2r-factory-watch.service` on the GPU workstation.
