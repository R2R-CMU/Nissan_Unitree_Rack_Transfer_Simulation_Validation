# Re-render a G1 transfer in Blender

Both station tabs can show the full workcell, a third-person G1 chase camera, either rack, the gripper and active trim, the head RGB camera or the AprilTag docking camera. The chase camera turns with the measured pelvis heading. The head view uses the torso-mounted D435 pose from the G1 URDF. The docking camera has a separate, level pelvis mount. Only the docking camera drives AprilTag navigation.

The five factory views draw the Blender mesh, material and camera graph through a persistent NVIDIA EGL viewport. The two onboard cameras use native MuJoCo optics. A separately selectable native Blender EEVEE or Cycles pass supports higher-quality presentation rendering. Every moving link and workpiece follows its recorded rigid transform. The presentation lights, far wall and cameras are visual additions.

The [current compact film source](../media/rack-order-source.json) links directly to its physical scene, complete trajectory, run outcome, rendered time interval and arm–body clearance report. The [three-family stock plate](../media/rack-stock.jpg) shows geometric proxies with test grasp tabs and tracking markers.

Every MP4 has a neighboring `.render.json` file with the scene and trajectory SHA-256 hashes, physics backend, gait, simulated time range, sampled state indices, playback speed and controller phases. The timecode shows simulation time. Playback at 2× halves the viewing time.

The [three-family sequence](../media/three-family-proof.jpg) comes from a separate 137.16-second native MuJoCo run that placed one of each trim family. Its [seven synchronized views](results/compact-ui/three-family-native/film-views.json) were rendered on the RTX 5090.

## Record the seven cameras

On the RTX 5090 workstation, record a completed run with one command. All videos share the same sampled joint states, start time, duration and frame rate. The view manifest includes file hashes, the final order count and the actual source of the onboard images.

```sh
~/.local/share/r2r-blender-4.5/bin/python -m sim_kitting.fullstack.blender_recording \
  path/to/completed-run --output-dir path/to/recordings --prefix film --fps 25
```

A run with a stock-visible `eye/frames.jsonl` capture uses the original docking-camera JPEGs. Between captures the stream holds its most recent sample. For older traces, MuJoCo reconstructs the physical sensor at each recorded pose and OpenCV detects the 36h11 tags. All native sensor previews include the free workpieces in MuJoCo visual group 3. The G1 head camera has no detection overlay. The per-frame simulation clock advances at 1× and includes the last pose. The encoded length can differ from the physics clock by up to half a video frame.

The live worker consumes `pose.json` and `view.json` in the job directory. Operator and developer can select cameras independently. Role metadata names the completed JPEG and its simulation time. A camera change also updates the display while the simulated robot is paused.

## Verify the B-pillar transfer

The [hand-camera sequence](../media/grip-proof.jpg) follows the same free body from S08 to D08. A separate native MuJoCo geom-ID pass and a Blender body-ID pass measure the visible outline at six recorded poses. The two silhouettes overlap by 98.1–99.4%, including the carry and the final rest on the destination shelf. [Measurements](results/compact-ui/s08-to-d08/grip-visibility.json)

The [36.2-second presentation film](../media/hand-proof.mp4) shows one completed RTX 5090 Warp transfer at 1×. Native Blender EEVEE renders each frame. The camera starts wide and switches to the right hand as the G1 picks up and seats the part. Its companion [render manifest](../media/hand-proof.render.json) identifies the source trajectory, simulated time and frame rate.

## Make a replay

From the project root, point `--scene` and `--trace` to files from the same run. The renderer supports relocating the project to a different machine. Python 3.11 and Blender's official `bpy` distribution run separately from the operator application.

```sh
uv run --python 3.11 --with bpy==4.5.3 --with mujoco==3.3.7 --with Pillow --with imageio-ffmpeg \
  python -m sim_kitting.fullstack.blender_replay \
  --scene sim_kitting/fullstack/results/sonic-warp/scene.xml \
  --trace sim_kitting/fullstack/results/sonic-warp/trajectory.npz \
  --output replay.mp4 --width 1280 --height 638 --samples 12 --fps 18 --speed 2
```

The supplied presentation film follows the complete RTX 5090 rollout with NVIDIA SONIC and AprilTag docking. Its final caption records the wrist–shelf contact. The replay holds the last recorded state for 1.5 seconds so the result can be read.

The command produces a 1280 × 720 film including the timecode strip. `--camera overview` keeps a fixed view throughout. The default camera shows the source approach, the fingers during extraction and insertion, and the full G1 during the carry. For a still, add `--still 12 --camera hands` and use a `.jpg` or `.png` filename. For the actual onboard view, choose `--camera dock_rgb`.

## Render newly completed operator jobs

The team GPU worker runs MuJoCo Warp and Blender. Its Blender interpreter is installed at `/home/r2r/.local/share/r2r-blender-4.5/bin/python` on the RTX 5090. Run the replay command from the worker's project directory with `R2R_BLENDER_REQUIRE_DEVICE="RTX 5090"` or `--require-device "RTX 5090"` to enforce the GPU choice. The command stops if the specified card cannot render. The metadata records the hostname, active Cycles devices, driver and GPU UUID. Set the live service to the same strict mode.

The browser receives JPEGs from a persistent renderer that reads measured poses. Its camera label gives the simulation time of the displayed image. The physics clock can run ahead between pictures. The sampled viewing cadence depends on GPU load. Three recorded poses produced three distinct RTX 5090 images in the [render-service check](results/blender-live-5090.json).

To install Blender for local visual development, use the following environment. Local Mac renders identify Metal in the sidecar.

```sh
uv venv --python 3.11 sim_kitting/fullstack/.blender-env
uv pip install --python sim_kitting/fullstack/.blender-env/bin/python bpy==4.5.3 mujoco==3.3.7 imageio-ffmpeg==0.8.2 Pillow==12.3.0 moderngl==5.13.0 glcontext==3.1.0 opencv-python-headless==4.11.0.86
export R2R_BLENDER_PYTHON="$PWD/sim_kitting/fullstack/.blender-env/bin/python"
```

## Compare the camera images

Render a `dock_rgb` PNG where the live MuJoCo camera can see a tag, then run the camera check. It re-creates the original sensor image from exactly the same state, decodes both images independently and compares the four pixel corners of every visible AprilTag. The side-by-side image marks each matching tag. The JSON records the maximum and median pixel shift. In the released SONIC run, both renderers decoded the same three tags on the approach and the same three at the destination. The largest corner shifts were 1 pixel and 2 pixels respectively at 960 × 540. [Camera measurements](results/blender-camera-validation.json)

```sh
sim_kitting/.venv/bin/python -m sim_kitting.fullstack.blender_camera_check \
  --scene sim_kitting/fullstack/results/sonic-warp/scene.xml \
  --trace sim_kitting/fullstack/results/sonic-warp/trajectory.npz \
  --blender-frame onboard.png --output camera-check.jpg
```

The compact scene uses one low, wide supplier rack with a 3 × 5 field of horizontal cubbies and one taller sequencing dolly with a 3 × 5 field of narrow, numbered pockets. Their openings meet at a 90° aisle turn. Closed casters, metal uprights, apron, pocket hems and slot IDs stay attached to the physical fixtures. Only the presentation lighting and small fabric-surface relief are added in Blender. Boston Dynamics shows the flat supply cubbies and numbered upright pockets in its [sequencing film](https://bostondynamics.com/video/pick-carry-place-repeat/) and describes the inlet-to-dolly work order in its [engineering account](https://bostondynamics.com/blog/getting-real-with-humanoids/).

The reference for separating physics from presentation rendering is [ABC Sim's recorded-rollout workflow](https://github.com/amazon-far/abc/blob/main/abc_sim/rendering/blender/README.md). The physical workcell follows the supplier-container to sequencing-dolly task in [Boston Dynamics' Atlas demonstration](https://bostondynamics.com/video/atlas-goes-hands-on/). Workcell dimensions and automotive parts are proxies.

## Render a rack order

Pass a batch's scene and trajectory to the same replay command. The camera finds the source and assembly shelves in the compiled scene. It opens on the complete rack layout, follows each real workpiece through its move, and shows the destination inventory at completion. The caption gives the current slot pair, part family and number of verified deposits. A stopped trial retains its last controller state and its actual inventory.

A continuous batch trace supplies one entry per physics sample for `time`, `qpos`, `phase`, `order_index`, `active_part`, `source_slot` and `target_slot`. Slots and order indices are zero-based. `active_part` is the MuJoCo body name (for example `part_14`). Place the matching `summary.json` with the trace to include the order, deposit events, final inventory, gait and compute backend. The renderer only reads the saved states.

Use `--camera inventory --still 0` for the stocked workcell or `--camera destination --still SECONDS` for the assembly racks at a recorded instant. For pictures of the three stocked parts use the command below with paths from the recorded run. The pictures include the geometric proxies, their physical grasp tabs and their optical markers.

```sh
sim_kitting/fullstack/.blender-env/bin/python -m sim_kitting.fullstack.blender_stock \
  --scene path/to/scene.xml --trace path/to/trajectory.npz --output rack-stock.jpg
```
