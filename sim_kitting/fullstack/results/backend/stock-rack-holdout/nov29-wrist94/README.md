# Does a wrist camera help the G1 place parts?

Across three matched starts, the G1 completed one transfer with each camera setup. The clearest benefit of the wrist camera was at S14. It helped the right hand lift the B-pillar trim and carry it to the destination. The part dropped during placement. At S08 the robot finished with either setup. At S03 the hatch controller could see the wrist feed but its specialized pickup code only uses the head feed.

## Three sensor conditions

Every run used the same 94 printed tags, stock rack, physical parts, starting configuration and controller settings. The robot used its encoders and IMU in all conditions. We reused the existing head-only orders. We then tested a camera on the right wrist and separately ran the same mounted G1 with wrist acquisition disabled. The latter two had identical compiled contact geometry, mass, inertia, camera calibration and motor schedules. The casing and bracket add two contact shapes. Although their geometry declares 12 g and 3 g, MuJoCo’s explicit wrist-link mass stays at 0.457415 kg. Model the added wrist inertia before a physical deployment.

| Configuration | Unaided transfers | Dropped parts | Required help | Successful cycle |
|---|---:|---:|---:|---:|
| Head only, bare wrist | 1/3 | 1/3 | 2/3 | 37.761 s |
| Head only, camera mounted | 1/3 | 1/3 | 2/3 | 35.100 s |
| Head and wrist, camera mounted | 1/3 | 1/3 | 2/3 | 35.520 s |

The RTX 5090 ran MuJoCo Warp and rendered the sensors. The Core i9-14900K ran the policy and vision. These orders used zero new human-video, teleoperation or simulation training episodes. Across the three two-camera runs, the 95th percentile of policy update time ranged from 8.91 to 17.00 ms. The comparison did not benchmark Jetson. Each condition has one success, all at D08, so these times do not establish a speed advantage or general reliability.

## Individual orders and recordings

| Source → destination | Configuration | Result | Drops | Time to outcome | Recorded views |
|---|---|---|---:|---:|---|
| S14 → D14 | Head only, bare wrist | Could not pinch the part | 0 | 26.339 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=grip) |
| S14 → D14 | Head only, camera mounted | Could not pinch the part | 0 | 26.339 s | [Head](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-3964273196-head-rgbd-s14&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-3964273196-head-rgbd-s14&camera=grip) |
| S14 → D14 | Head and wrist, camera mounted | Placement could not be verified | 1 | 38.101 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-wrist-rgbd-s14&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-wrist-rgbd-s14&camera=grip) · [Wrist sensor](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-wrist-rgbd-s14&camera=policy-wrist) |
| S08 → D08 | Head only, bare wrist | Placed unaided | 0 | 37.761 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=grip) |
| S08 → D08 | Head only, camera mounted | Placed unaided | 0 | 35.100 s | [Head](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-2081721030-head-rgbd-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-2081721030-head-rgbd-s08&camera=grip) |
| S08 → D08 | Head and wrist, camera mounted | Placed unaided | 0 | 35.520 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-wrist-rgbd-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-wrist-rgbd-s08&camera=grip) · [Wrist sensor](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-wrist-rgbd-s08&camera=policy-wrist) |
| S03 → D03 | Head only, bare wrist | Could not withdraw the part | 1 | 17.399 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=grip) |
| S03 → D03 | Head only, camera mounted | Placement could not be verified | 1 | 38.421 s | [Head](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-4195496235-head-rgbd-s03&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-wristdark94-bb-4195496235-head-rgbd-s03&camera=grip) |
| S03 → D03 | Head and wrist, camera mounted | Lost the view at pickup | 0 | 17.319 s | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=grip) · [Wrist sensor](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-wrist-rgbd-s03&camera=policy-wrist) |

## What the wrist camera contributed

We first replayed every real sensor stream from the simulated G1 in a world containing the robot alone. That reproduced every logged motor command. We then replayed the same two-camera bus with only the wrist frames withheld, keeping the measured head images, joints and IMU identical. Once a command differs on this replay, the saved physical trajectory cannot predict what would happen under the alternative command.

| Order | Wrist frames | Frames decoding the requested serial | Part poses accepted from wrist | First changed motor command with wrist hidden |
|---|---:|---:|---:|---|
| S14 | 220 | 85 | 26 | 5.960 s, right elbow, 4.52° |
| S08 | 200 | 179 | 8 | None over the recorded trial |
| S03 | 118 | 61 | 0 | None over the recorded trial |

![Two synchronized head and wrist camera exposures during pickup](matched-sensor-images.png)

At S14, the mounted head-only run lifted the part 10 mm and stopped without a pinch. The wrist-enabled run lifted it 277 mm. At S08, the eight accepted wrist pose estimates left the recorded commands unchanged when withheld on the same sensor trajectory. At S03, 61 wrist images contained a readable serial. The top-row hatch alignment and withdrawal code reads the head view. The wrist produced no accepted part poses in that run. The equal-mount head-only run nevertheless reached the destination before dropping the hatch. The independently simulated repetitions show small sensor and command differences before the first wrist exposure, so differences between their outcomes cannot be assigned to camera input alone.

The wrist captured RGB and registered depth on demand during manipulation. Its 25 fps station recording holds its last genuine exposure between acquisitions. All 75 recordings cover their original trials and can be viewed on the station. [Archived control views](reused-control-movies.json)

## Could the wrist measure the hatch pose?

In a separate offline check, we estimated the hatch pose from the wrist images and registered depth alone, using the known printed label dimensions. We saved all estimates before loading the physics state to score them. Of 118 wrist images, 61 yielded an estimate. Among those 61, median error was 0.48 mm and 0.98°. The 95th percentile was 1.33 mm and 2.03°. Only six estimates came during withdrawal, and the last arrived at 12.68 s, roughly 4.64 s before the robot stopped. The gaps in coverage and the accuracy of real depth measurements still matter. This estimator has only been tested on recorded simulation images. [Per-image estimates and coverage](s03-wrist-camera-errors.json)

[Protocol](protocol.json) · [Identical-mount control](mount-control.json) · [Physical scores and exact sensor replay](physical-results.json) · [Same-start timing](paired-clocks.json) · [Independent serial decoding](wrist-serial-sightings.json)
