# Robot Line Assistant

This is the Reel to Real team's factory operator interface connected to the local MuJoCo G1 kitting workcell. Its operator and manager views retain the team's status banner, controls, rack display, order builder and daily log. Camera images now come from MuJoCo. Jobs, outcomes and incidents come from the simulation process.

Start the console from the repository root in the project Python environment.

```sh
python -m sim_kitting.operator_ui.server
```

Open [Operator](http://127.0.0.1:8765/#operator) or [Manager](http://127.0.0.1:8765/#manager). Use **Load three-part example**, then **START** to run the recipe extracted from the sample demonstration clips. Each successful move transfers a part into its own fixture slot. The controller carries measured part poses into the next move. The last part stays in the workcell until you clear or restart the kit.

## Operator controls

- Choose **Factory aisle**, **Workcell**, **Source rack**, **Assembly fixture**, or **Robot** above the camera. The rack diagram shows where part centers lie relative to their assigned slots. The independent evaluation uses a tighter ground-truth test.
- **Pause** holds the task at its current step, and **Resume** continues the move. The physics clock keeps running while the controller holds position. **Stop** ends the current trial. **E-STOP** latches until released. To replay an interrupted move, release the latch, reset the trial and press **Start**. Reset restores the simulated layout from the last completed move.
- Build a kit of one to three moves, or import a JSON job. A kit needs a distinct source and fixture slot for every part. The form numbers slots 1–3. Job files use 0–2. Select a queued move to place it first.
- In a factory station, **Aisle carry → Walking-assisted** lets a separate free-base G1 walking model drive the loaded base from its measured planar position. The live split view shows the actual finger contacts and the walking model. The hand carries a free part, while docking, torso attitude and height remain supported. The commissioned benchmark uses the supported base.
- Before starting a kit, the **Grip** selector can load the alternate posture derived from 48 frames of a human-hand video. It changes the relative curl of three fingers. The commissioned grip is the default. The manager log records changes.
- Test conditions inject a missed grasp, a persistent miss, a dropped part or a misplaced part. The simulator checks the outcome and records attempts, retries and handoffs.
- **Manager → Parts catalog → Add part** stores a named simulation proxy based on one of the three built-in shapes. Enter full dimensions in millimeters and mass in grams. Valid ranges appear above the form. The operator can select the new part immediately. A physical simulation trial determines whether the current controller can handle that configuration.
- The KPI cards summarize local trials, including injected faults. The dashboard counts successful placements, dropped parts and moves that required operator help. Cycle time is the median simulated duration of completed moves. The code policy runs on the CPU. The commissioned grip uses zero teaching episodes. The video-derived grip uses one human video and zero teleoperation episodes. These counts describe the selected grip once, independent of the number of jobs. Walking-assisted carry also runs a pretrained Unitree gait on the local CPU. Video clips used to extract an imported recipe appear separately under the queue. The held-out benchmark link opens the experiment report.
- Run history, incident timestamps and part definitions survive a server restart. Each new console process opens with one air duct ready. The live queue and workstation pose last for the current process.

Before a kit runs, **Station** selects the front-access supply cart, top-loading tote, or open-bench fixture. The two factory layouts share the covered assembly rack. Use `--workcell bench` to run the open-bench comparison. The dashboard and held-out report follow the selected workcell. Pass `--speed 1` for target real-time playback or `--speed 8` for faster tests. The actual rate depends on the host. Use `--no-render` to display a schematic from live simulated positions. `--state-dir PATH` selects the SQLite journal, defaulting to `~/.local/state/r2r-kitting`. The server listens on the loopback interface.

## Browser regression check

Start a second console with an **empty, disposable state directory**, camera enabled, for example `python -m sim_kitting.operator_ui.server --port 8878 --speed 8 --state-dir /tmp/r2r-smoke-01`. With Node and Playwright installed, run:

```sh
node sim_kitting/operator_ui/smoke.cjs http://127.0.0.1:8878
```

The check exercises all controls, the rendered camera views, physical stock between three moves, failure handoff, manager records, adding a part, and mobile layout. For the restart check, stop the test server, relaunch it against the same directory, then run the same command with `--verify-restart`. Optional environment variables are `PLAYWRIGHT_MODULE`, `CHROME_PATH`, `SMOKE_RESULT` for JSON output and `SCREENSHOT_DIR` for browser captures.

## Source

The display layout and stylesheet derive from the team's [Robot Line Assistant](https://github.com/r2r-cmu/robot-ui/tree/7111d1505542211b51f0a523d6041f5b13e400f3) at commit `7111d1505542211b51f0a523d6041f5b13e400f3`. The local console replaces the upstream timed demonstration with this project's simulated camera and controller.
