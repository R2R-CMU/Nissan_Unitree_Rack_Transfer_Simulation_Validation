# Design references

The runtime follows a fixed program. Camera observations, finger contacts and placement checks decide which branch runs. Agent-assisted development happens offline. Running the operator console requires no model server, API key or GR00T weights.

| Source | How it informed the simulator |
|---|---|
| [SimEX](https://robo-simex.github.io/) and its [published plate-sorting policy](https://github.com/robo-simex/robo-simex.github.io/blob/bc166428010bb0a66a88288bbb5df0ee45a9517d/assets/code/plate_cap.py) | The main reference. SimEX reobserves a part after an unsuccessful action. Our program checks finger contact, retries a missed grasp from a fresh observation, and inspects the fixture after release. The workcell and controller here are independently implemented. |
| [Graph as Policy](https://github.com/graph-robots/graph-as-policy/tree/e572392cce48475d1ca4ba0f564d306e437a69cc) | The operator can trace each order through named perception, manipulation and verification steps. Every transition appears in the event log. |
| [ASPIRE](https://github.com/NVlabs/ASPIRE/tree/fa00f0ef2bc1d91d594b9aa502c22133c9f538f7) | We replayed failed seeds during development, adjusted the motion and used fresh release seeds to test the revision. |
| [Reconstruct, Practice, Go Real](https://rpg-robot.github.io/) | A demonstration supplies the sequence to practice. Perturbed starting positions and contact faults test the same reusable skills. A measured Nissan cell would be needed for the real-world stage. |
| [RoboSimStudio](https://github.com/robosimstudio/robosimstudio/tree/81f38a35c385bf8dc67485a61f7d1311d434ebe5) | We made rack geometry and contact materials explicit and tested sensitivity to part weight and friction. We built the rigid-body cell with MuJoCo. |

## Factory layout

[Boston Dynamics’ part-sequencing demonstration](https://bostondynamics.com/video/pick-carry-place-repeat/) shows a humanoid transporting automotive components between supplier storage and a sequencing cart. [Xiaomi’s November 2026 company report](https://ir.mi.com/static-files/e0d8d0c0-ee3e-40b3-9c2c-b31833e2abc9) identifies its test station as center-console side-cover sorting and reports two charging stops during eight hours of operation. Shi’s two reference images informed the rack openings, cart frames, shop floor and aisle. Their dimensions, materials, cycle times and reliability were never used as Nissan measurements.

ABC records a MuJoCo rollout and rerenders it in Blender with ray tracing. The compact Nissan cell follows that workflow. Its live camera and presentation movie use the same robot pose and free workpiece coordinates that the 5090 physics worker produced. The original Atlas footage shows the flat pickup, loaded turn, and edge-on insertion used for the compact fixture. [ABC simulation](https://abc.bot/) · [Atlas Goes Hands On](https://bostondynamics.com/video/atlas-goes-hands-on/) · [Boston Dynamics on part sequencing](https://bostondynamics.com/blog/getting-real-with-humanoids/)

## Models and operator software

- [Unitree’s G1/Dex3 and H1-2 model files](https://github.com/unitreerobotics/xr_teleoperate/tree/817fb00c63cde15e5f24a0f8fa08e1e33ed89d3b/assets). The simulation adapts the source MJCF at load time. The source meshes and upstream notice accompany the release.
- [Reel to Real’s Robot Line Assistant](https://github.com/R2R-CMU/robot-ui/tree/7111d1505542211b51f0a523d6041f5b13e400f3). The local edition connects the team’s interface to the running simulator, camera views and persistent run history.
- [100 Days of Hands](https://fouheylab.eecs.umich.edu/~dandans/projects/100DOH/). The offline proof of concept tracks a red toy being set on a table in a public research clip. The saved recipe identifies the source file and its hash. The downloadable bundle includes the derived measurements and generated fixture videos. It excludes the original human footage.
- [NVIDIA Video to Data Challenge](https://huggingface.co/datasets/nvidia/video_to_data_challenge/tree/5f68335f3acc802033d1e80728c1633197521de8/track_3/public/videos/chunk-000/observation.images.ego_cam_a). For a separate finger-retargeting experiment, we used seconds 1.0–3.5 of episode 11, where a person holds a cup. We estimated right-hand joint bends offline with the [OpenCV Zoo palm and hand models](https://github.com/opencv/opencv_zoo/tree/48b10fa505aeb51fbd127fc60a5c660040e823b7/models/handpose_estimation_mediapipe), then mapped relative thumb, index and middle finger flexion to bounded Dex3 commands. OpenCV Zoo model files and their Apache 2.0 notice ship under `demonstrations/hand_tracking`.

The separate free-base locomotion study reuses [Unitree RL Gym's G1 walking controller](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b/deploy) under the accompanying BSD 3-Clause notice. The NumPy version was checked against its original recurrent network over ten sequential inputs. The maximum absolute action difference was 0.0000012. Human demonstrations teach grasp posture offline. The same controller also drives the walking-assisted carry option in a separate, coupled locomotion simulation.
