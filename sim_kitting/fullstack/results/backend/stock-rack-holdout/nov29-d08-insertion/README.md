# Keeping the right hand clear of the D08 side divider

The original controller seated 2/3 matched orders; the clearance controller seated 3/3. These are three starts on one route.

The G1 carries an upper B-pillar trim from S08 to D08 in the original rack. The comparison uses the same 13 rack-mounted AprilTags, a single head RGB camera, joint encoders and an IMU. The opening is 225 mm wide. The two longitudinal supports, part markings and all collision geometry match across layouts.

The original controller moves forward as the insertion clock advances. The candidate checks the lateral position of the held part and right middle finger using the last head-camera grip measurement and encoder readings. When the part is more than 35 mm off center or the middle-finger reference is within 45 mm of a divider, the robot pauses forward motion and shifts its stance. It resumes when the part is within 22 mm of center and finger clearance exceeds 53 mm. A continuous 12-second hold prompts the operator to help. The final seating target is identical.

| Start | Controller | Outcome | Drops | Help | Time to outcome | Trial |
|---|---|---|---:|---:|---:|---|
| 2071254244 | Original | placement_unverified_by_camera | 1 | 1 | 84.96 s | [Head camera](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Clearance gate | Seated | 0 | 0 | 49.93 s | [Head camera](http://100.122.29.80:8770/history?run=pillar-center-stance-bn-2071254244-head-rgb-s08&camera=policy-head) |
| 2554518947 | Original | Seated | 0 | 0 | 40.94 s | [Head camera](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Clearance gate | Seated | 0 | 0 | 38.88 s | [Head camera](http://100.122.29.80:8770/history?run=pillar-center-stance-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 4031608169 | Original | Seated | 0 | 0 | 37.92 s | [Head camera](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4031608169-head-rgb-s08&camera=policy-head) |
| 4031608169 | Clearance gate | Seated | 0 | 0 | 41.50 s | [Head camera](http://100.122.29.80:8770/history?run=pillar-center-stance-bn-4031608169-head-rgb-s08&camera=policy-head) |

Seeds 2071254244 (previous drop) and 2554518947 (previous success) were available during controller development. Seed 4031608169 was chosen before collecting either result. Each run used zero training episodes. Completion time applies only to seated, unaided transfers. A request for help ends a trial.

Verified 48 of 48 full-length browser recordings. Each includes the original policy camera and seven rendered observer angles. [Paired data](results.json) · [Protocol](protocol.json)

## Where the original insertion went wrong

The baseline first crossed the candidate's clearance threshold at 26.10 s. The first sampled divider contact occurred at 27.60 s, against the part. At contact, the robot estimated the part was 42 mm off the slot center toward the negative-y divider. The independent physics trace measured 46 mm. The middle finger reached the same divider later. These contact reconstructions use saved robot and part positions at 10 Hz. Control used only camera and onboard readings.

[Compare the measured lateral position and divider contacts](D08-insertion-clearance.jpg)

On the failing baseline’s original head-camera and encoder stream, both policies issued identical motor commands through the pre-insertion phase. The clearance policy first requested a hold at 26.06 s, about 1.54 s before the first sampled divider contact. At the first insertion tick the modified progress clock trails the original by one control tick (20 ms). The resulting small command difference precedes the first clearance hold. [Identical-input check](2071254244-same-input.json)

On seed 2071254244, the candidate entered the clearance hold 14 time(s). The right hand touched the negative-y divider in 0 of 138 insertion samples and the part touched it in 26.

On seed 2554518947, the candidate entered the clearance hold 0 time(s). The right hand touched the negative-y divider in 0 of 37 insertion samples and the part touched it in 0.

On seed 4031608169, the candidate entered the clearance hold 12 time(s). The right hand touched the negative-y divider in 0 of 99 insertion samples and the part touched it in 15.

## Restarting from the same held-part pose

Both controllers replayed 1286 archived motor and sensor ticks to the same pre-insertion pose at 25.70 s. Each then used new head-camera images, with MuJoCo’s solver warm-start cleared. These diagnostic continuations are excluded from the full-order totals.

- Control requested help 15.26 s after restart. The independent evaluator credited 0 placements. The part fell to the floor, 1027.25 mm from its intended position. [Physical score and contact trace](continuation-control/score.json)
- Candidate requested help 26.35 s after restart. The independent evaluator credited 0 placements. The part came to rest across the D07 and D08 shelves, 93.39 mm from its intended position. [Physical score and contact trace](continuation-candidate/score.json)
