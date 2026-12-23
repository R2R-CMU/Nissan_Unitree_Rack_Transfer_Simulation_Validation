# Legs bench: insertion and release with the arm on the robot's own legs

Status: DIAGNOSTIC. Simulation only. No claim about placement, balance or policy results. Results are reported as registered,
including failed cases and wrong predictions.

## Purpose
Test whether the right arm can carry the held part into the rack opening while the body is held by a hold law on its own legs
(feet on the floor, nothing fixed), and what happens at the release. Each case starts from a recorded state of a walk: recorded
positions with zero velocities (privileged start).

## What is in this folder
- `legs_bench_insert.py`: insertion bench, a cleaned copy of `bench8.py` (only the workcell path became an environment variable).
  Used for cases 5a, 5b, 5c and 7-*.
- `bench9d.py`: release bench (insertion, lowering, shelf detection from the arm torques, opening, withdrawal, stand), public copy of the
  bench9d version. With `BENCH_RACK_SHIFT` unset (0,0,0) it is the release bench of case 6a. `BENCH_RACK_SHIFT=dx,dy,yaw` moves the
  destination rack against the plan (cases 8-*; yaw in degrees about the pelvis, shift in mm). Case 6a itself ran with `bench9c.py`
  (sha256 23cc6cf500ee7f40); the proof below compares bench9d with case 6a.
- `place_check.py`: placement verdict of a recording, from the release code's `place_eval.score` (the verdict is the `placed` field).
  Needs the `trimstack` package (env `RELEASE_CODE`; this repository's root works, it has the same `place_eval.py`) and env `TRIM_ROOT`.
- `release_distance.py`: distances of the part to the rack for a release run (own code): part to shelf at detection and at opening,
  smallest part to divider distance before the opening (sampled every 50 ms), first stored record with part-rack contact (time, summed rack force).
  Used by `results_table.py` for release rows.
- `plan_release.py`: the planner of the lowering and withdrawal files (code only). It needs the route modules and planner package of the lead's
  workspace (env `ROUTE_CODE`, `PLANNER_CODE`), not in this folder, so it cannot be run from the repository alone. Its output files are not committed.
- Cases 6-0 and 6-1 used `bench9b.py` (not in this folder; hash in the registration).
- `compare_bitwise.py`: bit-by-bit comparison of two bench outputs (wall-clock key `wall_s` excluded; `--common` compares only the keys both files have).
- `results_table.py`: reads the outputs listed in `cases.tsv` and writes `results.csv` (one line per case; absent files are 'missing').
  Needs env `TRIM_ROOT` for the release distances.
- `cases.tsv`: case list (case, store label, file name, type). `stores_example.json`: how store labels map to local folders.
  (`cases.tsv` is the example to follow; the store folders stay on the workstation.)
- `results.csv`: the summary table produced by `results_table.py` from the workstation outputs (snapshot 23 Dec, after cases 8-1 to 8-6).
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
- `log_verdict`: the PASS or NOT PASSED line of the run log, as written by the run. For release runs the log says "PASS (place_eval separately)"; the placed flag is read from `place_check.py` (the file), not from this column.
- `part_shelf_at_detection_mm`, `part_shelf_at_opening_mm`: part to shelf distance at the detection and at the opening (mm; about 0 means touching; release rows only).
- `part_divider_min_before_opening_mm`: smallest part to divider distance before the opening (mm, sampled every 50 ms).
- `first_part_rack_contact_s`, `first_part_rack_force_N`: first stored 10 ms record in which the part touches the rack (time, s; summed rack force of that record, N; `none` if no contact). Before the lowering only the divider can be touched; the shelf is touched from the lowering on. Contacts shorter than 10 ms can be missed, so `part_rack_max_N` is a lower bound.
- `part_rack_max_N` and `robot_rack_max_N` are sampled every 10 ms in all benches, so they are lower bounds. In bench9c and bench9d the count of robot-rack contact steps is checked every 1 ms step.

## Privileged inputs (stay on the workstation; not in the repository)
These are needed to repeat the runs. Their sha256 is given so a repeat can check them.
- Recorded walk `transit-s13-out2-r1` (start of cases 5a to 8): `trajectory.npz` sha256 a8598792bb4c870692fe9f186adabd754e0436d1ba5726cd6e91dd75ad8518c3;
  `bus.npz` sha256 94768d44f1899e3e0034d22073c9b0e7c31437d479865a44005dae75ae657753.
- Series 7: six recorded walks (seeds 21 to 26, `transit-s<seed>-v13-r1` folders) with their start rows; one new path per rest pose from
  `rest_path.py` (true pose). Their file hashes are NOT listed here or in the registration, except the case 7-21b path (38570e79652cc229, registration). The six path files still need hashes.
- Case 5c path `lead_OUT2_stop8_slow14.npz` (first piece stretched in time by 1.4): sha256 6f5960ef7a07889ef947862def59ee6e84bb30628bcc5cdf18fd5e3f92c1205e.
- Case 5b path `lead_OUT2_stop8.npz`: sha256 34691493c31bc217a22d8cb0dc1dac1658c4f568c41a0c6b6638bb9520022b14.
- Lowering `rel_lower.npz` (cases 5 to 8): sha256 74323dfe8caa5f8a61388facb509d0ec3afe5a764156f34c732a53b14b03058e.
  Lowering for check 6-1 `rel_lower_free2mm.npz`: sha256 bc29f08ffcecb5ff32c3c2d8162176b215e5d36761556ee0ec032a81284374e7.
- Withdrawal `rel_withdraw.npz`: sha256 c5dd68821a82656b8c9e3c1fff93ceb6351f59fe8acbda25d86b18ff6a521d18.
- Open posture `open_by_name.json`: sha256 ec228c4481f7da61bbc968ab12496909742a0bcfb04ea79323ccec2cf100c1d0.
- Workcell model: `g1_free.xml` (folder given by TRIM_ROOT) sha256 e35256def8779a3f71cb31e1836e5e20cf5a551b947ecc5cd048b0e5ac7a545b.
  It refers to 471 external mesh files; a manifest over their names and sha256 (sorted by name) is a51ab74f091d925b39578579b0db75c272b0f9b7caa30cd6518969735c8cc164.
- Path files are made by the insertion path planner from the CAD of the robot and the rack drawing, using the recorded start pose. The lowering and
  withdrawal files (`plan_release.py`) are planned from the true end pose of the earlier identical run (privileged; stated in the registrations). The planner code is not in this folder.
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

Release (cases 6a and 8-x, `bench9d.py`; the lowering and withdrawal files come from `plan_release.py`):
    export TRIM_ROOT=<folder with g1_free.xml> MUJOCO_GL=egl OMP_NUM_THREADS=2 BENCH_RUN=<recorded walk folder> BENCH_T0=26.96
    export ARMHOLD_KI=0 BENCH_DET_N=0.2 [BENCH_RACK_SHIFT=dx,dy,yaw]    # shift in mm and degrees; unset = case 6a
    python -B bench9d.py <repo root> <PATH.npz> <OUT.npz> 10000 1 1.5 <rel_lower.npz> <rel_withdraw.npz> <open_by_name.json>
    python -B release_distance.py <OUT.npz>     # with TRIM_ROOT: distances (JSON)
    python -B place_check.py <OUT.npz>          # placed verdict (needs RELEASE_CODE and TRIM_ROOT)
    python -B results_table.py cases.tsv stores.json results.csv    # with TRIM_ROOT
A release run takes about 8 to 9 minutes (491 to 554 s measured); an insertion run about 3 to 6 minutes.
Arguments: attitude weight 10000, reaction feedforward 1, path start 1.5 s, 3.0 s after the path. The command above with the 5c path is
case 5c. Proof: case 5c was rerun with the public code and these arguments (run 23 Dec, store-proof). Every array in the output is identical in bytes to
the stored case 5c output, except `wall_s` (wall-clock). This holds on the workstation's MuJoCo, numpy and Python versions only; other versions
may differ in the last bits.

## Cases (short; full registrations in registration_legs_bench_v1.txt)
- 5a: NOT PASSED by the registered rule (body rotation 0.52 deg at 4.47 s, limit 0.5 deg). Predictions wrong for slip and shelf contact.
- 5b: NOT PASSED by the registered rule (rotation 0.57 deg).
- 5c: PASS (rotation 0.299 deg, position 1.89 mm).
- 6-0 and 6-1: identity and detector checks with bench9b; not results. 6-0 reproduces 5c up to the end of the insertion. Both show NOT PASSED
  because they are checks, not runs of the rules.
- 6a: release on the legs (bench9c): placed as registered; slip before the opening 7.78 mm.
- 7-21 to 7-26: series 7 from six recorded walks. Passed: 22, 23, 25. Not passed: 21 (fall), 24 and 26 (body turn at take-over). The registered prediction (5 of 6 passed) was wrong. Extra case 7-21b (seed 21, later start row): NOT PASSED, body 0.637 deg; predicted PASS.
- 8-1 to 8-6: release with a displaced rack (bench9d), the rack moved against the plan by the error sizes of a camera measurement.
  Case 8 shows the tolerance of ONE motion against a displaced rack, not independent repeats. Where nothing touches the rack before the
  shelf, the motion is the same as 6a and only the rack stands elsewhere, so the keys repeat 6a (case 8-4: same keys as 6a except wall_s).
  From `release_distance.py` and the registration: 8-1 and 8-5 touch the divider before the lowering (8-5 at 14.09 s, 2.69 N; 8-1 at 15.69 s, 0.12 N); 8-2, 8-3, 8-4 and 8-6 first touch the rack at the shelf at 18.41 s, as 6a, and touch the divider only after the opening (about 21.0 s). 8-3 and 8-4 are identical to 6a in the common keys except wall_s, 8-2 and 8-6 are identical to 6a up to 20.97 s and end with more tilt (5.2 and 5.6 deg, against 3.1 deg in 6a). Placed True in 6 of 6 (registered prediction 5 of 6); one motion, not six repeats.
  Cases not yet run are 'missing' in the table.

## Rules
- Each case is registered before its launch: prediction, rules and limits are written first; results are appended after.
- Failed cases stay in the table. A wrong prediction is written as wrong.
- Start states that violate the rules are reported as invalid, not left out.
- No change of friction, collision masks, welds or teleports. The part is never welded.

## Proof of bench9d against case 6a
Run 23 Dec through the simulation gate (normal lane), `BENCH_RACK_SHIFT` unset, the inputs of case 6a (registration line 'REGISTRATION (proof')
and output `armhold_bench9d_proof_6a.npz`. Result (23 Dec): IDENTICAL in every common array except `wall_s`, checked with `compare_bitwise.py --common`. bench9d writes two extra keys
(`pelvis0`, `rack_shift`) that bench9c did not write; they are not compared. Command: `compare_bitwise.py case6a.npz armhold_bench9d_proof_6a.npz --common`.
The bench9d public copy has sha256 d4b6c2b7ed0a2d31... (first 16 hex characters; the full value is printed by sha256sum). The stored run and this proof are on the workstation only.

## Limits
- The insertion path is planned with the true start pose (privileged). No sensors in the loop.
- Diagnostic only: not a placement claim and not a policy result.
- Results depend on the frozen code version and the input files listed above.
