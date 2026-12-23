# Legs bench: insertion and release with the arm on the robot's own legs

Status: DIAGNOSTIC. Simulation only. No claim about placement, balance or policy results. Results are reported as registered,
including failed cases and wrong predictions.

## Purpose
Test whether the right arm can carry the held part into the rack opening while the body is held by a hold law on its own legs
(feet on the floor, nothing fixed), and what happens at the release. Each case starts from a recorded state of a walk: recorded
positions with zero velocities (privileged start).

## What is in this folder
- `legs_bench_insert.py`: insertion bench, a cleaned copy of `bench8.py` (only the workcell path became an environment variable).
  Used for cases 5a, 5b, 5c and 7-*. Cases 6-* and 8-* ran with `bench9b.py`, `bench9c.py` and `bench9d.py` (release bench and
  checks). Those scripts are NOT in this folder; their sha256 values are in the registration. So the 6-* and 8-* rows can be read
  but not repeated from here.
- `compare_bitwise.py`: bit-by-bit comparison of two bench outputs (wall-clock key `wall_s` excluded).
- `results_table.py`: reads the outputs listed in `cases.tsv` and writes `results.csv` (one line per case; absent files are 'missing').
- `cases.tsv`: case list (case, store label, file name, type). `stores_example.json`: how store labels map to local folders.
- `results.csv`: the summary table produced by `results_table.py` from the workstation outputs (snapshot 23 Dec, after case 8-4).
- `registration_legs_bench_v1.txt`: the registrations as written before each launch, with local names replaced by labels.

## Columns of results.csv
- `case`, `type` (insertion / check / release, and which bench script), `status` (read or missing).
- `rot_max_deg`: largest body attitude error (degrees) over the run; limit 0.5 deg in the registered rules.
- `pos_max_mm`: largest body position error of the pelvis (mm); limit 3 mm.
- `pressure_min_L_mm`, `pressure_min_R_mm`: smallest distance of the centre of pressure to the sole edge, left and right foot (mm); limit 10 mm.
- `feet_move_max_mm`: largest foot displacement (mm); limit 3 mm.
- `load_min_N`: smallest foot normal load (N). The first stored row is a start artefact; the registration says so.
- `slip_max_mm`: largest in-hand slip of the part (mm). In release runs this includes the hand's withdrawal after the opening (about 225 mm).
- `slip_before_open_mm`: largest slip before the opening (release runs only, from `t_open`); the value to compare with the 25 mm limit.
- `slip_end_mm`: slip at the last stored row.
- `arm_err_max_mrad`: largest arm tracking error (mrad).
- `robot_rack_max_N`, `part_rack_max_N`: largest contact force of the robot and of the part with the rack (N, summed over contacts).
- `other_contacts_max`: other contacts counted by the bench (0 in all cases).
- `part_end_x`, `part_end_y`, `part_end_z`: part position at the last row (m).
- `log_verdict`: the PASS or NOT PASSED line of the run log, as written by the run. For release runs the log says "PASS (place_eval separately)"; the placed flag is read from the registration result text, not from this column.

## Privileged inputs (stay on the workstation; not in the repository)
These are needed to repeat the runs. Their sha256 is given so a repeat can check them.
- Recorded walk `transit-s13-out2-r1` (start of cases 5a to 8): `trajectory.npz` sha256 a8598792bb4c870692fe9f186adabd754e0436d1ba5726cd6e91dd75ad8518c3;
  `bus.npz` sha256 94768d44f1899e3e0034d22073c9b0e7c31437d479865a44005dae75ae657753.
- Series 7: six recorded walks (seeds 21 to 26, `transit-s<seed>-v13-r1` folders) with their start rows; one new path per rest pose from
  `rest_path.py` (true pose). Their file hashes are listed in the registration; the case 7-21b path is 38570e79652cc229 (registration).
- Case 5c path `lead_OUT2_stop8_slow14.npz` (first piece stretched in time by 1.4): sha256 6f5960ef7a07889ef947862def59ee6e84bb30628bcc5cdf18fd5e3f92c1205e.
- Case 5b path `lead_OUT2_stop8.npz`: sha256 34691493c31bc217a22d8cb0dc1dac1658c4f568c41a0c6b6638bb9520022b14.
- Lowering `rel_lower.npz` (cases 5 to 8): sha256 74323dfe8caa5f8a61388facb509d0ec3afe5a764156f34c732a53b14b03058e.
  Lowering for check 6-1 `rel_lower_free2mm.npz`: sha256 bc29f08ffcecb5ff32c3c2d8162176b215e5d36761556ee0ec032a81284374e7.
- Withdrawal `rel_withdraw.npz`: sha256 c5dd68821a82656b8c9e3c1fff93ceb6351f59fe8acbda25d86b18ff6a521d18.
- Open posture `open_by_name.json`: sha256 ec228c4481f7da61bbc968ab12496909742a0bcfb04ea79323ccec2cf100c1d0.
- Workcell model: `g1_free.xml` (folder given by TRIM_ROOT) sha256 e35256def8779a3f71cb31e1836e5e20cf5a551b947ecc5cd048b0e5ac7a545b.
  It refers to 471 external mesh files; a manifest over their names and sha256 (sorted by name) is a51ab74f091d925b39578579b0db75c272b0f9b7caa30cd6518969735c8cc164.
- Path files are made by the lead's planner from the CAD of the robot and the rack drawing, using the recorded start pose. The lowering and
  withdrawal files are planned from the true end pose of the earlier identical run (privileged; stated in the registrations). The planner is not in this folder.
- Truth used during the run: the bench uses the true centre of mass and true mass of the held part (`part_comp`), and the hold law gets the
  noise-free true attitude. Both are privileged. No sensors are in the loop.

## Code (in the repository)
- `trimstack/armhold_law.py` (sha256 2abc6f7899770e1fa63c50574f3a4f6e7c117dc9dd46c2d45bd28428ee97b8f4),
  `trimstack/standlqr.py` (sha256 4faad29cebebc05146a8a4f27761356ec1286b2b38c0d938060489407e9b51d3),
  `trimstack/tablelaw.py` (sha256 5e871308c5ac5b6e8f4e2657e4e223efaccbb33ad864c5d4a7d4612a89ac15bf).
- Law commit 9e2504451, public as origin/dev/body-hold 7013edc42 (the branch this folder is part of).

## How to run
    export TRIM_ROOT=<folder with g1_free.xml> MUJOCO_GL=egl OMP_NUM_THREADS=2
    export BENCH_RUN=<recorded walk folder> BENCH_T0=26.96
    export ARMHOLD_KI=0          # 0 for 5b, 5c and 7-*; case 5a used 0.5
    python -B legs_bench_insert.py <repo root containing trimstack/> <PATH.npz> <OUT.npz> 10000 1 1.5 3.0
Arguments: attitude weight 10000, reaction feedforward 1, path start 1.5 s, 3.0 s after the path. The command above with the 5c path is
case 5c. A full run takes about 4 minutes.
Proof: case 5c was rerun with the public code and these arguments (run 23 Dec, store-proof). Every array in the output is identical in bytes to
the stored case 5c output, except `wall_s` (wall-clock). This holds on the workstation's MuJoCo, numpy and Python versions only; other versions
may differ in the last bits.

## Cases (short; full registrations in registration_legs_bench_v1.txt)
- 5a: NOT PASSED by the registered rule (body rotation 0.52 deg at 4.47 s, limit 0.5 deg). Predictions wrong for slip and shelf contact.
- 5b: NOT PASSED by the registered rule (rotation 0.57 deg).
- 5c: PASS (rotation 0.299 deg, position 1.89 mm).
- 6-0 and 6-1: identity and detector checks with bench9b; not results. 6-0 reproduces 5c up to the end of the insertion. Both show NOT PASSED
  because they are checks, not runs of the rules.
- 6a: release on the legs (bench9c): placed as registered; slip before the opening 7.78 mm.
- 7-21 to 7-26, 7-21b: series 7 from six recorded walks. Passed: 22, 23, 25, 24 not. A fall at 21 and body turn at take-over at 24 and 26 (see registration). The registered prediction (5 of 6 passed) was wrong.
- 8-1 and 8-4: release with a displaced rack (bench9d). Case 8-4 has the same keys as 6a except wall_s (its rack shift of 4 mm in x changes the depth only), so it is not a second independent success.
  Cases 8-2, 8-3, 8-5, 8-6: see the table (missing when not yet run).

## Rules
- Each case is registered before its launch: prediction, rules and limits are written first; results are appended after.
- Failed cases stay in the table. A wrong prediction is written as wrong.
- Start states that violate the rules are reported as invalid, not left out.
- No change of friction, collision masks, welds or teleports. The part is never welded.

## Limits
- The insertion path is planned with the true start pose (privileged). No sensors in the loop.
- Diagnostic only: not a placement claim and not a policy result.
- Results depend on the frozen code version and the input files listed above.
