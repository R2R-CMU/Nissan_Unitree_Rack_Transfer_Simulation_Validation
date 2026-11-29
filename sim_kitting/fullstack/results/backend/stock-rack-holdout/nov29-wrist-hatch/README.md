# Can wrist feedback keep the upper hatch trim in the G1’s grasp?

Both controllers started at the source rack with the same mounted right-wrist RGB-D camera, head RGB-D camera, encoders, IMU, original physical rack and 94 printed tags. The new control uses wrist depth and the requested part’s serial to center the hand on the pickup boss while the head loses sight of it. It also checks the visible part for movement relative to the palm and can use static rack marks from the wrist during withdrawal.

| Start | Controller | Outcome | Dropped | Needed help | Time to outcome | Max lift | Recording |
|---|---|---|---:|---:|---:|---:|---|
| Earlier start | Original | source withdrawal view lost | 0 | 1 | 17.319 s | 78.0 mm | [Wrist](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=policy-wrist) · [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=policy-head) · [Grasp](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=grip) |
| Earlier start | Wrist-guided hatch pickup | head localization lost | 1 | 1 | 37.120 s | 231.6 mm | [Wrist](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4195496235-head-wrist-rgbd-s03&camera=policy-wrist) · [Head](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4195496235-head-wrist-rgbd-s03&camera=policy-head) · [Grasp](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4195496235-head-wrist-rgbd-s03&camera=grip) |
| Fresh start | Original | no pinch | 0 | 1 | 27.759 s | 34.4 mm | [Wrist](http://100.122.29.80:8770/history?run=stock-tags94-ba-4103520263-head-wrist-rgbd-s03&camera=policy-wrist) · [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-4103520263-head-wrist-rgbd-s03&camera=policy-head) · [Grasp](http://100.122.29.80:8770/history?run=stock-tags94-ba-4103520263-head-wrist-rgbd-s03&camera=grip) |
| Fresh start | Wrist-guided hatch pickup | head localization lost | 1 | 1 | 16.180 s | 23.2 mm | [Wrist](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4103520263-head-wrist-rgbd-s03&camera=policy-wrist) · [Head](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4103520263-head-wrist-rgbd-s03&camera=policy-head) · [Grasp](http://100.122.29.80:8770/history?run=stock-hatchwrist-bc-4103520263-head-wrist-rgbd-s03&camera=grip) |

## Did the wrist measurements change what the robot did?

For each candidate we replayed the measured robot bus in an empty, robot-only calibration model. The full candidate reproduced every recorded motor command. A second controller received the exact same head and wrist pixels and all the same measured joint and IMU samples, but used the original hatch pickup logic. This isolates what the new wrist feedback contributed. A replay on a fixed trace does not predict how an alternative command would change the physical trajectory.

| Candidate start | Wrist pickup-center fixes | Wrist rack fixes | Palm-relative load checks | First change in motor command |
|---|---:|---:|---:|---|
| 4195496235 | 35 | 1 | 41 | 4.600 s, right elbow, 2.04° |
| 4103520263 | 23 | 0 | 0 | 5.940 s, right wrist yaw, 1.48° |

## Physical contact

Contacts below were reconstructed only for scoring at 50 Hz from the stored physical trajectories. Opposing contact means the right thumb touched the hatch at the same sample as the index or middle finger. The controller had no access to these labels.

- **4195496235, original control.** Samples with opposing finger contact by phase — close 42, lift 51, extract 127. Last opposing contact was at 15.28 s. Recorded fixture contact — source rack through 17.32 s.
- **4195496235, wrist feedback.** Samples with opposing finger contact by phase — close 44, lift 51, extract 211, inspect_load 4, carry 3. Last opposing contact was at 15.80 s. Recorded fixture contact — source rack through 15.92 s, floor through 37.12 s.
- **4103520263, original control.** Samples with opposing finger contact by phase — none. Recorded fixture contact — source rack through 27.76 s.
- **4103520263, wrist feedback.** Samples with opposing finger contact by phase — retry_open 1. Last opposing contact was at 11.02 s. Recorded fixture contact — source rack through 12.78 s, floor through 16.18 s.

On the earlier start the hand withdrew 277 mm and the camera confirmed the load at 15.74 s. The requested wrist roll jumped 2.23 rad on the next 20 ms control update. Opposing contact ended at 15.80 s, all hand contact ended at 15.84 s, and the hatch hit the floor at 16.18 s. The eventual localization alarm followed the loss. On the fresh start, the thumb and an opposing finger touched the hatch together for just one sampled instant. The part fell at the source. Both failure modes matter before treating an improved pickup as a complete transfer.

## Nissan measures

- **Original control.** 0/2 completed unaided, 0/2 dropped, 2/2 needed help. Successful cycle time was unavailable. The 95th percentile control update took 13.14–21.30 ms across the two runs.
- **Wrist feedback.** 0/2 completed unaided, 2/2 dropped, 2/2 needed help. Successful cycle time was unavailable. The 95th percentile control update took 14.97–19.50 ms across the two runs.

All four orders used zero new human-video, teleoperation or simulation training episodes. The RTX 5090 ran physics and camera rendering. The i9-14900K ran vision and control. No Jetson measurement was made. One earlier failure and one previously untested start form this two-case engineering check.

[Protocol](protocol.json) · [Earlier start](S03-4195496235.json) · [Fresh start](S03-4103520263.json)

[Follow-up test of the wrist command during carry](handoff.md)
