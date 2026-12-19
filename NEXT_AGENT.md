# Nissan trim transfer on the RTX 5090

## Start here

Read `/home/r2r/nissan_workcell_2026-12-13/CHANGES.md` first, then `AGENT_PROMPT.md` in that directory, this continuation, and `validation/december/README.md`. Read the actual input documents as directed in the assignment. Preserve the release byte for byte. Recheck the current checkout, services, active runs and results. Do not assume this handoff is newer than a teammate's work.

**Scope is simulation only.** Never connect to a robot, publish motor commands, authorize a lab trial or make a plant readiness claim. The handoff decision is **no go for hardware**.

The owner updated the station, development, sensor and manipulation rules. This continuation takes precedence on those points. Execute the complete assignment, including its validation stages. The current working branch is `main`. Commit and push verified changes to the existing team GitHub repository as BillyChern at meaningful checkpoints and about every 30 minutes during active development. The owner also authorized the simulation at the team's original port 8770 to advance to tested builds. Stage and verify before a switch. Do not start scheduled jobs, rewrite history or discard a colleague's work. Keep all scans, supplier documents, videos, customer geometry, trajectory data, raw logs, private weights and authentication material off public GitHub. Preserve the complete evidence tree on the workstation and push the sanitized per-run outcome and checksums for each run, including failures. Do not run a blind recursive git add.

**Owner directive, 18 December 2026 (study plan Amendment 13).** "focus on retention unlock all the phases!!! we need to get things done and then keep perfecting it", then widened minutes later to "focus not only on retention but everything and unlock all the phases!!!".
- Develop every phase now, in one continuous simulation: pick, hold, loaded walk, destination dock, insertion, release, verification and return.
- Where this file says loaded walking or placement stays locked until gate 1 passes, that now applies to qualification claims, not to development.
- Label every development result with the gate that is still pending.
- All other rules stand.

## Operating rules for every policy revision

- **No privileged information.** Apply this rule to perception, navigation, SONIC, docking, grasp selection, tracking, recovery, action timing and every success or stop decision. Allow a requested work order, approved CAD, an empty static rack map, robot kinematics, calibrated sensors and causal estimates from their measurements. Treat a requested slot as a request. Check occupancy, pose and clearance from observations.
- Only the simulator and an isolated evaluator may use true part, rack, robot or camera transforms, initialization offsets, random seeds, contacts, segmentation, solver state or future frames. Do not pass these through files, payload metadata, library placements, control events or observer video. Use a separate estimated scene for planning. A sensor timestamp is allowed. A ground-truth signal to advance a phase is forbidden. Stop or reacquire when the evidence is stale, ambiguous or missing.
- **Right arm and right Dex3-1 only** for reaching, grasping, reorienting, carrying, inserting and releasing. The left arm may move for gait, balance or clearance. Never brace, catch, assist or manipulate with it. Reject a scored attempt if it touches a part or rack. Count opposing contacts on the same selected part from the right fingers only. These contacts belong to evaluation, never control.
- **Both source and destination racks may carry AprilTags and cameras.** Wrist cameras are permitted. Try a right-wrist camera first when the hand occludes the head view. Never place a tag, marker, camera or artificial visual cue on a part, even in the simulator. A tag supplies information only through detection in an allowed camera image. Use measured intrinsics and extrinsics or documented simulation assumptions. Estimate moving wrist transforms from encoders and kinematics. Never substitute exact simulator transforms.
- Start with the head camera, joint encoders and IMU. Compare head alone with right-wrist vision, rack tags, rack cameras and combinations as needed on identical jobs and seeds. Vary start pose, part position and orientation, rack registration, sensor noise, occlusion, frame age and loss. Measure success, losses, misplacements, cycle time, operator help, compute and installation effort. Remove one camera or tag at a time. Prefer the smallest configuration that preserves the best demonstrated reliability and speed on held-out trials. Do not claim an untested configuration is necessary or optimal.
- Regenerate a library from each CAD and the right Dex3-1 model. Use multiple part-relative grasps per placement and symmetry. Rank them online using observed pose, uncertainty, reachable approach, finger clearance, load, withdrawal path, carry and insertion. Reuse motion, navigation and recovery across parts. Repeat with unseen geometry and poses without per-part controller edits.
- Before promotion, verify the observation allowlist and the lack of hidden data channels. Replay the complete recorded input stream, including the final no-command decision, with evaluator files withheld or altered. Identical sensor inputs must yield identical decisions. Attempt to inject forbidden fields, stale frames and mixed-hand contacts. A replay match is a regression check, not proof of sensor realism or end-to-end success.
- **Promote verified partial or complete simulation builds to [the original station](http://100.122.29.80:8770/whole-body).** A partial build must reproduce its advertised phase from the operator UI, pass the input and right-arm checks and stop cleanly at its validated limit. Label the scope and failures in the UI. Keep the original legacy station reachable through [the old link](http://100.122.29.80:8770/whole-body-old), which redirects to the preserved 8771 service. Retain previous builds and records for rollback. Never replace the live station with an unverified experiment or interrupt an active run. Follow the release steps below.

## Locate and verify

```bash
cd /home/r2r/nissan-dec-main
export TRIM_ROOT=/home/r2r/nissan_workcell_2026-12-13
export TRIM_RUNS=/home/r2r/nissan-dec-runs
export TRIM_MODELS=/home/r2r/nissan-8770-backup-20261213/weights
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
P=/home/r2r/nissan-dec-runtime/bin/python
git status --short --branch
git remote -v
git fetch origin
git log -4 --oneline
git rev-list --left-right --count HEAD...origin/main
git config user.name
gh api user --jq .login
systemctl --user show nissan-dec-station r2r-factory-watch nissan-trim-review -p ActiveState -p WorkingDirectory
readlink -f /home/r2r/nissan-dec-serving
cat /home/r2r/nissan-dec-serving/revision
nvidia-smi
df -h /home
"$P" -m trimstack.job
(cd "$TRIM_ROOT" && sha256sum --quiet -c SHA256SUMS)
```

Use the actual tailnet address from `tailscale ip -4` or the station environment. Check /health, /whole-body, /catalog, /state, /results, and active user sessions before touching a service. Never print credentials. The existing release branch `release/8770-2026-12-13` at `da8a63828b4267595ad23e48f57b7fb50a2e9663` reconstructs the previous two source trees. Keep that branch frozen. The original source trees and records are also intact on disk. The old unit is `r2r-factory-watch.service` with a reversible port-only override to 8771. The geometry review on 8786 is independent. Leave both alone. The current simulation is `nissan-dec-station.service` on 8770. Its initial deployed build is `2383cc96ece7be4b48bed08ea9c9e3ca8b7d312a`. The checkout may have newer evidence or fixes. Never edit a served build in place.

## Latest verified partial build

At this handoff [the primary station](http://100.122.29.80:8770/whole-body) serves `c532ecd0`. Confirm the current revision using /health. The legacy shortcut and both UI tabs were tested. The previous serving build remains frozen. Do not change any service merely because you started this assignment.

Review [the right-hand recording](http://100.122.29.80:8770/whole-body?run=cell-20261214T003638-95c338&view=grip#developer) and [the regression data](validation/december/right_hand_regression.json). The nominal S13 approach withdrew the short trim 507.1 mm with no left-arm contacts. During a 6.999 s hold it shifted 23.868 mm and rotated 8.297°. Retention failed. Leave loaded walking and placement locked until qualified. This repeats a prior condition and gives no new estimate of general reliability.

The controller receives a filtered nominal design, a work order, a part-relative grasp bank and a time-checked sensor stream. The input schema currently admits head RGB and optical depth, joint positions and velocities, pelvis gyro and acceleration. No new hardware is implied. Extend the schema and replay format explicitly before using a new sensor. Keep observer video separate. The file export is a data filter, not an operating system sandbox. Check the worker's environment, imported code and file access for leaks on each change.

## Reproduce the actual baseline

The code already contains a free G1, a right Dex3-1 grasp generator, head-based registration, a physical pick sequence, a restricted SONIC approach, contact and displacement scoring, and a two-tab station. Preserve proven behavior while closing failures. Do not return to the 15-cell proxy. Use `scene.json` and the 30 source and 18 destination openings. No markers or artificial grip features on any part. The baseline uses unmarked racks. Test tags and cameras on either or both racks when helpful. The current head camera is simulated and uncalibrated. Depth is required by the current geometric estimator. The RGB-only fallback rejects unsupported estimates. It is not a competitive monocular baseline.

Inspect the live run `cell-20261214T002312-c5cef1` and command-line run `walk13e`. Their control and trajectory files matched. They are one repeated nominal condition, never independent successes. The 65 mm brake setting, planted-foot alignment and downward wrist turn are intentional. The 50 mm brake trial `walk13d` had shelf contact and missed the grasp. The new program ends at the source. Carry, placement and return have never qualified.

```bash
(cd /home/r2r/nissan-dec-builds/2383cc96ece7be4b48bed08ea9c9e3ca8b7d312a && "$P" -m trimstack.sensor_replay walk13e)
(cd /home/r2r/nissan-dec-builds/c532ecd0a6ee63e5ef1dacbf9d5e84a28c697060 && "$P" -m trimstack.sensor_replay cell-20261214T003638-95c338)
"$P" -m unittest trimstack.test_sensor_contract trimstack.test_hand_audit
"$P" -m trimstack.grasp_tests /home/r2r/dec_grasp_dev/repro_01 /home/r2r/dec_grasp_dev/pinch_01
"$P" -m trimstack.check_archive validation/december/development.json "/tmp/r2r-check-$(date +%s).json"
```

The replay test requires matching code hashes. Use the matching immutable build when HEAD advances. Use a separate run directory with copies of the exact active libraries for all new development. Do not replace the live banks. The early libraries, B banks and active banks are distinct. Inspect each trial's `library.json` and `config.json`. Store a separate study plan before running.

```bash
LIVE=$TRIM_RUNS
export TRIM_RUNS=$(mktemp -d /home/r2r/nissan-dev-XXXXXXXX)
cp -a "$LIVE/libraries" "$TRIM_RUNS/libraries"
"$P" -m trimstack.engine --slot S13 --stock --walk --id check-01
"$P" -m trimstack.record --blend check-01
"$P" -m trimstack.matrix compare-01 paired
"$P" -m trimstack.matrix nominal-01 stock --jobs 3
"$P" -m trimstack.matrix shifted-01 shift --jobs 3
"$P" -m trimstack.record
```

Use unique IDs for every attempt. Run GPU comparisons sequentially and log contention. Never overwrite, delete, backdate or silently skip a failed trial. Inspect the engine's timing and timestep, backend, warnings, contact and constraint capacity. Dynamic programs may fail with zero subprocess exit status. Read the audit. Use the guide in `validation/december/grasps/README.md` to regenerate the libraries and add new unseen parts with the same ingestion interface. The pillar needs the inverse-section fallback. Do not hard-code a winning grasp ID or use a holdout for tuning.

## Work through these gates in order

1. **Fix retention before attempting a loaded walk.** Inspect S13–S24 in holdD and both loss cases in shiftD. Turning a short trim downward preserved contact for seven seconds in all 12 nominal starts. It shifted roughly 20–26 mm and 7–8° during that hold. No trial passed the drift screen. The measured seven-second interval excludes the motion into the hanging pose. Track the whole motion from grip closure as well. Review the raw slip curves in `/home/r2r/dec_motion_dev/dec_evidence/motion/`. Compute a stable wrist-relative pose from real sensor channels using visible surfaces and encoder kinematics. Treat occlusion, estimator disagreement or unobservable motion as a stop. Test a different opposing finger pair, a grasp nearer the center of mass, or a supported regrasp while the part is still on the shelf. Reject reconstructed clip surfaces and contact proxies that disagree with the scanned skin. Use actual joint and actuator limits. Do not increase friction, weld a part, prescribe a root transform, or inject a desired object motion.
2. **Solve the long trim and pillar cover.** The deployed station only pulls these a short distance before stopping. The long part is still mostly inside the rack. Full-pull experiments lost support or failed to engage. For each case, inspect raw solver evidence under `/home/r2r/dec_motion_dev/dec_motion_dev/` and fixture results under `/home/r2r/dec_grasp_dev/`. Test a configuration that reduces the gravity moment as the rear clears. If the right hand alone cannot produce the required wrench within limits, quantify that limitation before proposing any hardware change. Never invent a fixture or shrink the stock. Check the measured geometry of the opposite short trim before enabling paired placement.
3. **Make observation and docking reusable.** The current walk entry point accepts only S13. Generalize localization to both racks using the permitted physical sensor streams. Test recovery at S27 and S30 where previous views were rejected. Reobserve before contact and verify clearance and neighbors after withdrawal. Distinguish failed vision, wrong opening, infeasible wrist, posture, slip and unsupported part. Do not use ground truth, simulator IDs or hidden random seeds in policy code. Keep the sensor replay and stale-frame tests green. Choose the production sensor and tag layout through controlled comparisons.
4. **Test loaded motion in simulation only after the grip is stable.** The provisional engineering screen requires at least seven seconds without lost opposition, no fixture contact, over 10 mm clearance, over 50 mm floor margin and at most 5 mm and 3° drift. These are internal diagnostics. Tighten them to actual insertion tolerance if needed. Make the runtime transition from measured sensors independently of the truth evaluator. Check load, balance, self-collision, grip drift, braking, turning and the full swept shape. Side-stepping failed the earlier unloaded gait test. Do not assume it works. Never reset the robot or part between phases.
5. **Complete insertion, inspection and return.** Observe destination occupancy and orientation again. Enforce real kit capacity and next-open row order, validate the rear and neighbor clearance, remove contact under control and check release. Return to the start. Preserve every retry and keep the same clock. Human review must cover correct slot, orientation, accessible end without overhang and retention while the rack moves. Keep the fixed released rack unchanged and design a separate measured moving-rack test. No mock signatures or automatic approvals.
6. **Run the complete validation plan from AGENT_PROMPT.md and KPI.md.** Reserve new CAD holdouts and blind seeds before tuning. Report nominal, perturbed and unseen outcomes separately. Include sufficient trials per family and condition, confidence intervals with assumptions, every failure, interventions, actual median and p95 cycle time from Start through return, and native versus Warp differences. At least 100 per condition is the stated evidence goal once integrated. No reclassification of development probes. Use the exact official v2 scorer and the same plant footage for both methods. No edge or extra-demonstration claim without the specified tests.
7. **Ship only tested simulation changes.** Verify browser start, pause, resume, stop, history search, camera switching, full-length films, Blender versus recorded state and clear failure reporting. Preserve all previous builds, libraries, service definitions and recordings. Use a fresh staging port with separate output. Freeze a committed revision with `bash trimstack/freeze.sh HEAD`. Validate the staged process from that immutable directory with the matching TRIM_REVISION. Check the live job and any active encoding first. When idle, switch the serving symlink and the matching revision environment together, restart only nissan-dec-station, then verify health, the operator and developer tabs, recording ranges, previous station and review URLs. Roll back both the environment and symlink on any failure. Never change the live service for an untested experiment.
8. **Keep the team informed.** At each checkpoint, inspect the diff, tests, sensitive-data boundary, author and remote. Push clean source, tests, documentation and sanitized numerical evidence to origin/main. Fetch and reconcile other contributors' work normally. No force push. Explicitly report the served commit separately from the latest Git commit, new evidence paths, worst cases, blockers and what physical deployment would still require. If a gate fails, preserve that exact failure, investigate alternatives and report a no-go. Never claim the full rack-to-rack job or all KPIs have succeeded on the basis of a pickup.

## Replaying the gate-1 confirmatory runs (15 December)

The 300 runs on seeds 5600–5899 were recorded before run configs always stored `index_clear`. Replay them with `TRIM_INDEX_CLEAR_DEV=0.005`. Replay runs recorded from `9c7fd73c` onward without that variable, because their configs record every policy setting.
