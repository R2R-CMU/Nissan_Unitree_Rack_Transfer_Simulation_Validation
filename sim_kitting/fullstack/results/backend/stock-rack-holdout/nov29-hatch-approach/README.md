# A lower wrist approach to the hatch trim

S09 sits below another shelf. During the first original shipment, the right wrist repeatedly met the upright front edge of that shelf. We lowered the open-hand approach from 48 mm to 15 mm above the estimated pickup point and ran the two predeclared 15-part shipments. The final grasp height, rack, gait and sensors were identical.

| Start | Approach | Parts attempted / 15 | Placed unaided | Drops | Help | Simulated time | Right wrist touching the front shelf edge during S09 entry | Playback |
|---|---|---:|---:|---:|---:|---:|---|---|
| 4196986951 | 48 mm | 2/15 | 1 | 0 | 1 | 157.24 s | 752/1095 (68.7%) | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip) |
| 4196986951 | 15 mm | 2/15 | 1 | 0 | 1 | 156.68 s | 101/1097 (9.2%) | [Head](http://100.122.29.80:8770/history?run=stock-hatch-approach-bh-4196986951-head-rgbd-shipment&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-hatch-approach-bh-4196986951-head-rgbd-shipment&camera=grip) |
| 3420235617 | 48 mm | 2/15 | 1 | 0 | 1 | 161.64 s | 289/1091 (26.5%) | [Head](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=grip) |
| 3420235617 | 15 mm | 2/15 | 1 | 0 | 1 | 165.22 s | 0/1082 (0.0%) | [Head](http://100.122.29.80:8770/history?run=stock-hatch-approach-bh-3420235617-head-rgbd-shipment&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-hatch-approach-bh-3420235617-head-rgbd-shipment&camera=grip) |

The contact column counts any right-wrist link touching the upright face of the shelf above S09 on every fifth motor tick during entry. An order that stops before S09 cannot measure that clearance.

## Order outcomes

- Start 4196986951, 48 mm. S08 → D08 placed (34.84 s). S09 → D09 sensor execution timeout (120.02 s). 13 parts did not run.
  At shutdown, the first B-pillar was released in D08, 3.6 mm from the specified pose and moving at 0.000 m/s.
  Against the shelf supporting the S09 part, the right middle finger contacted 3/1095 samples and the index finger contacted 0/1095.
  The wrist touched the upright shelf face in 752/1095 entry samples, a horizontal shelf face in 0 and a side face in 0.
- Start 4196986951, 15 mm. S08 → D08 placed (34.48 s). S09 → D09 sensor execution timeout (120.00 s). 13 parts did not run.
  At shutdown, the first B-pillar was released in D08, 7.4 mm from the specified pose and moving at 0.000 m/s.
  Against the shelf supporting the S09 part, the right middle finger contacted 465/1097 samples and the index finger contacted 44/1097.
  The wrist touched the upright shelf face in 101/1097 entry samples, a horizontal shelf face in 0 and a side face in 0.
- On the same original head images and encoder/IMU history for this start, both approaches issued 2,321 identical motor commands. The first difference was at 46.42 s on S09 during reach pre.
- In independent physics runs with this same start, the first motor outputs differed at 0.02 s. The matched-input check above isolates the software change.
- Start 3420235617, 48 mm. S08 → D08 placed (39.42 s). S09 → D09 sensor execution timeout (120.02 s). 13 parts did not run.
  At shutdown, the first B-pillar was released in D08, 14.4 mm from the specified pose and moving at 0.000 m/s.
  Against the shelf supporting the S09 part, the right middle finger contacted 390/1091 samples and the index finger contacted 0/1091.
  The wrist touched the upright shelf face in 289/1091 entry samples, a horizontal shelf face in 2 and a side face in 0.
- Start 3420235617, 15 mm. S08 → D08 placed (40.36 s). S09 → D09 sensor execution timeout (120.01 s). 13 parts did not run.
  At shutdown, the first B-pillar was released in D08, 13.9 mm from the specified pose and moving at 0.000 m/s.
  Against the shelf supporting the S09 part, the right middle finger contacted 33/1082 samples and the index finger contacted 529/1082.
  The wrist touched the upright shelf face in 0/1082 entry samples, a horizontal shelf face in 0 and a side face in 0.
- On the same original head images and encoder/IMU history for this start, both approaches issued 2,557 identical motor commands. The first difference was at 51.15 s on S09 during reach pre.
- In independent physics runs with this same start, the first motor outputs differed at 0.02 s. The matched-input check above isolates the software change.

On the start that exposed the obstruction, the lower approach gave the wrist more clearance at the front edge, but brought the fingers into contact with the shelf supporting the part. The robot still could not advance to the grasp. This test holds rack height and guides fixed.

## Evidence

- 48 mm: 0/2 shipments finished, 2/4 attempted parts placed unaided, 0/4 dropped and 2/4 required help.
- 15 mm: 0/2 shipments finished, 2/4 attempted parts placed unaided, 0/4 dropped and 2/4 required help.

The G1 used head color and depth, joint encoders and IMU. The scorer independently checked physical contacts and final seating. Across the four shipments, replay reproduced 32,051 updates from 4,763 head exposures. All 32 films decoded through the end. The RTX 5090 simulated physics and cameras. The i9-14900K ran inference. No new training episodes were used.

[Predeclared change](protocol.json) · [Exact waypoint change](approach.diff) · [Per-order state, contacts, timestamps and all camera receipts](results.json)
