# G1 locomotion and CUDA physics validation

The operator console runs the stocked workcell. The commands below reproduce the earlier single-part commissioning trials. From the project root on Linux with an NVIDIA driver, install Python 3.12 and run the following. [Stocked workcell](README.md) The first run downloads approximately 825 MiB of NVIDIA model weights. Each file is checked against its release hash. Keep the downloaded model license alongside the weights.

```sh
uv venv --python 3.12 sim_kitting/fullstack/.warp-env
uv pip install --python sim_kitting/fullstack/.warp-env/bin/python -r sim_kitting/fullstack/warp-requirements.txt
MUJOCO_GL=egl sim_kitting/fullstack/.warp-env/bin/python -m sim_kitting.fullstack.sonic_rack --device cuda:0 --navigation --fetch --part air_duct --seed 0 --out runs/air-duct
```

Each job writes its MJCF, a 50 Hz trajectory of free-base and joint positions and motor commands, and a JSON score. Use the robot and workpiece coordinates in that trajectory for animation. The station, cameras and collision objects are in the same model. The source and target arguments use 0, 1 and 2 for the three slots. The three commissioning part names were `air_duct`, `a_pillar_trim` and `sill_trim`. A first Blender render may need to resolve the model's mesh and tag asset paths on a different machine.

## What executes

The camera reads AprilTag 36h11 markers. The navigation code fuses the optical pose, IMU and foot odometry, then requests a speed and heading. The SONIC kinematic planner uses those commands to generate a motion reference. Its encoder and decoder run every 20 ms. The G1 leg motors receive joint torques at 500 Hz. The manipulation program controls the waist, arm and Dex3 hand and supplies its commanded posture to SONIC. All loaded walking and grasp dynamics take place in one MuJoCo Warp state. The palm and fingers transfer the load through contact.

The RTX 5090 runs MuJoCo Warp's contact solver and integrates the positions and velocities. ONNX Runtime runs SONIC on the CPU. The host observes the resulting state using MuJoCo's kinematics, ray and camera interfaces. The completed physical runs in the evidence directory identify the device, number of physics steps, camera fixes, loaded footfalls, part clearance and final placement error. Later trials also sample solved **GPU normal forces** at 50 Hz to corroborate finger contact, destination support, floor contact and robot-to-rack bumps. A few centimetres of placement error or a collision in this proxy rack needs investigation before hardware commissioning.

The stocked runner records solved hand-to-workpiece contacts at each 2 ms physics step for both hands and every piece. The optional on-device PD loop calculates gravity compensation between Warp step1 and step2. On the RTX 5090, a 400-step torque comparison measured maximum differences of 0.00000012 radians and 0.00000023 N·m on the two-link test. [Torque validation](results/backend/torque-cycle.json)

## Test the contact response

Add `--guard-n 25` to interrupt at a modeled 25 N robot-to-fixture contact. The simulation cancels the current gait horizon, reduces arm impedance, and commands a short moving retreat before returning control to the operator. Add `--monitor-force` for a comparison that keeps executing the ordinary task after the threshold. The test writes per-contact timestamps, body names, force and direction to `fixture-contacts.jsonl`. The threshold is an experiment setting. A physical implementation needs calibrated sensing of rack collisions.

In a matched native run, both simulations followed the same poses until a 25 N impact. Over the next 1.2 s the guarded run reached 58 N and 6.34 N·s. Continuing the original command reached 163 N and 22.55 N·s. One CUDA trial hit the source roof at 188 N on the trigger step, then backed away. The last 0.3 s of retreat were clear. [Matched native test](results/contact-guard/matched-response.json) · [CUDA test](results/contact-guard/warp-replan-sill2.json)

## Isolate a subsystem

- To test the same contact world with Unitree's velocity gait, run `python -m sim_kitting.fullstack.warp_rack --device cuda:0 --navigation --out runs/unitree` with the Warp environment.
- To try SONIC only in the open aisle, add `--gait sonic-aisle` to the SONIC rack command. Unitree handles precision docking. The result records distance traveled exclusively under SONIC plus the number of grip observations in that interval.
- To test just SONIC motion tracking, run `python -m sim_kitting.fullstack.sonic --fetch --device native --out runs/sonic-walk`. This drives joint motors on the full-body G1 through NVIDIA's released walking reference for 9.10 seconds.
- To check CUDA availability and contact parity, run `python -m sim_kitting.fullstack.warp_backend --device cuda:0 --out runs/check.json`. Switch the device to `cpu` for Warp's CPU kernels. For the SONIC rack experiment, `--device native` selects native MuJoCo. CUDA and native runs should be scored separately.
- For a localization comparison, omit `--navigation` from a rack command. That run uses the simulator's global pose to dock.

MuJoCo and NVIDIA document the expected deployment interfaces. [MuJoCo Warp](https://mujoco.readthedocs.io/en/3.5.0/mjwarp/) · [SONIC model and license](https://huggingface.co/nvidia/GEAR-SONIC/tree/6733128a3d8a523b1418b06bca3cdf61c8b0987f) · [G1 reference implementation](https://github.com/NVlabs/GR00T-WholeBodyControl/tree/1e1ec4f5f27e6c3e03048f693bd7c60cce04afda/gear_sonic_deploy)
