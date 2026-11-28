# G1 locomotion inference

The station uses the Intel Core i9-14900K for the SONIC planner and tracker and the Unitree gait. The RTX 5090 runs the simulation. This benchmark ran each inference model separately from the simulator. It also ran the same inputs through an optional RTX 5090 inference provider. [Dashboard data](../inference-kpis.json)

| Warm batch-one call | Deployed CPU p50 / p95 | Shared RTX 5090 p50 / p95 | Timed calls |
| --- | ---: | ---: | ---: |
| SONIC planner | 51.27 / 57.90 ms | 334.83 / 380.08 ms | 70 |
| SONIC tracker, encoder then decoder | 5.43 / 6.11 ms | 44.58 / 59.70 ms | 350 |
| Unitree gait, deployed NumPy | 0.129 / 0.141 ms | — | 350 |
| Unitree gait, equivalent ONNX export | 0.044 / 0.050 ms | 9.06 / 11.94 ms | 350 |

The input bundle contains seven planner requests, 36 paired encoder/decoder requests and 70 gait observations with their recurrent state. Each came from an S09 to D09 rack run with the station's SONIC and Unitree controllers. Each timing includes returning the result to host memory. Laser ranging, image processing, control code, simulation and rendering are outside the measurement. The GPU load samples showed 98% utilization and 16 compute processes. An unloaded 5090 and an Orin would need separate tests.

The deployed CPU runtime was ONNX Runtime 1.32.0. A second test ran CPU and CUDA providers on ONNX Runtime 1.26.0 with the same inputs. The raw files contain hashes, warmups, timing percentiles, tensor shapes and per-session memory readings. The combined CUDA sessions used 1,802 MiB after warmup. The exported Unitree action matched the deployed NumPy policy within 0.000001 on every sample. The validation file compares CPU and GPU tracker outputs on all captured tensors and planner outputs on three inputs. [Validation results](output-comparison.json)

## Repeat the measurement

Use a scratch directory containing a `sim_kitting` symlink to the checkout's `sim_kitting` directory. Copy `captured-inference-inputs.npz`, `expected-unitree.npz`, and `unitree_g1_walk.onnx` there. The three SONIC model files belong in `sim_kitting/fullstack/.sonic-models/`. From the scratch directory, use the target device's ONNX Runtime environment to run `python /path/to/reproduce/r2r-profile-networks.py --tag cpu --out cpu.json`. For a CUDA-enabled runtime add `--gpu`, use a new output path, and ensure `nvidia-smi` can report per-process GPU memory. Set `OPENBLAS_NUM_THREADS=1` and `OMP_NUM_THREADS=1` for the comparison. The benchmark checks which provider actually executed the graph. It fails if no CUDA kernel ran for a requested GPU model.
