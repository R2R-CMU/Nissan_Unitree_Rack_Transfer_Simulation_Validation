# How few printed markers worked on the D08 route?

**13 rack-mounted tags completed 1 of 2 D08 validation starts.** One start had a known result with the 45-tag setup, and one was drawn before either layout was tested. The 13-marker count is an optimum for the training-image rule. The minimum hardware layout for reliable transfers remains open.

Two previously successful D08 training runs supplied the original head RGB images for selecting the signs. The smallest set that preserved the training visibility rule contained 13 AprilTags. The solver kept at least two fixed markers visible in each captured frame that originally saw two or more, and one when only one was visible. Frames where the head originally saw none added no constraint.

- **Source rack (7).** 106, 107, 110, 302, 307, 309, 312
- **Destination rack (6).** 197, 198, 199, 337, 339, 344
- On the source rack the three lower-frame tags sit below columns 1, 2 and 5. The four shelf tags sit at S03, S08, S10 and S13. On the destination rack the three lower-frame tags sit below columns 2, 3 and 4. The three shelf tags sit at D08, D10 and D15 (using the simulator’s numbered columns).
- The part retained its painted pose features of known spacing. The floor, wall and parts had zero printed tags.

| D08 start | Layout | Placed | Dropped | Needed help | Time to outcome | Seated error | Head recording |
|---|---|---:|---:|---:|---:|---|---|
| Earlier outcome known · 2554518947 | 45 tags | 1 | 0 | 0 | 34.60 s | 17.64 mm / 1.55° | [Watch](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-2554518947-head-rgb-s08&camera=policy-head) |
| Earlier outcome known · 2554518947 | 13 tags | 1 | 0 | 0 | 40.94 s | 16.70 mm / 1.98° | [Watch](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2554518947-head-rgb-s08&camera=policy-head) |
| Previously untested · 2071254244 | 45 tags | 0 | 0 | 1 | 24.78 s | — | [Watch](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-2071254244-head-rgb-s08&camera=policy-head) |
| Previously untested · 2071254244 | 13 tags | 0 | 1 | 1 | 84.96 s | — | [Watch](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2071254244-head-rgb-s08&camera=policy-head) |

The four runs take place in the original contact-based workcell, with one G1 head RGB camera, encoders and inertial data. All robot and part initial coordinates, collision geometry and controllers matched within each pair. The only change was the layout of printed landmarks and their matching entries in the surveyed map. Printed tags removed from the map were also removed from the rendered geometry. Printed mounts and all collision geometry were preserved.

32/32 station camera recordings validated. The workstation’s RTX 5090 ran physics and rendering, while the i9-14900K ran inference. Each work order used zero new training episodes. A failed trial has no valid completion time.

[Protocol and independent seed](protocol.json) · [Training-only marker selection](selected.json) · [Physical scores, sensor replay and camera verification](results.json)

## What happened on the new start?

The 45-tag trial requested help before insertion because the camera could not verify the part orientation. The 13-tag trial reached the destination but spent 51.0 seconds trying to insert. The right middle finger touched the requested D08 side divider in 173 of 511 samples. The part touched the divider in 70. The robot eventually opened its hand and the scorer recorded one dropped part. The final part pose was 369.4 mm from target. These are reconstructed contacts at 10 Hz with 0.5 mm separation tolerance. [Physical scoring](fresh-insertion-contacts.json)

During that insertion the G1 accepted a rack pose update on 379 of 402 head-camera exposures. It saw all 6 destination markers. These updates locate the robot relative to the rack. The grip and the orientation of the part are measured separately. [Head-camera replay](stock-route-sparse-bk-2071254244-head-rgb-s08-localization.json)

[Compare the physical transfers frame by frame](D08-recorded-transfers.jpg)
