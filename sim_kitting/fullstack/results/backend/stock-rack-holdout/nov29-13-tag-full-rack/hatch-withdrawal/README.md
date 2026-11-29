# Where the hatch loses its grip

The source shelf has a flat front edge. The top row also has a metal crossmember above its opening. On the bottom row, S12 scraped its shelf in two recorded failures. The same remedy would reduce the clearance available on S03, where the hand hit the overhead structure. The middle-row hatches in S06 and S09 stayed pinched through withdrawal in both head-color runs.

## What each camera and fixture saw

Every result below uses one actual trajectory. The opposing grasp requires thumb and index or middle finger contacts on the pickup face with normals over 120° apart. Exit is the first time the **whole** part passed the physical front edge. The rightmost column shows whether the pinch lasted until withdrawal ended.

| Source | Camera / signs | Last pinch (s) | Rear of part relative to shelf front at last pinch (mm) | Gap below part at that instant (mm) | Held at first exit | Held at withdrawal end |
|---|---|---:|---:|---:|---|---|
| [S03](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgb-s03&camera=grip) | RGB / 49 | 11.9 | 195.9 | 56.8 | no | no |
| [S03](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4195496235-head-rgb-s03&camera=grip) | RGB / 13 | 14.5 | -172.2 | — | yes | no |
| [S03](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip) | RGB-D / 49 | 12.7 | 163.2 | 54.0 | part never cleared | no |
| [S03](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-4195496235-head-rgbd-s03&camera=grip) | RGB-D / 49, extra grip | 12.5 | 52.1 | 1.9 | no | no |
| [S06](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4097399136-head-rgb-s06&camera=grip) | RGB / 49 | 14.9 | -129.0 | — | yes | yes |
| [S06](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4097399136-head-rgb-s06&camera=grip) | RGB / 13 | 14.8 | -120.6 | — | yes | yes |
| [S09](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgb-s09&camera=grip) | RGB / 49 | 15.0 | -101.9 | — | yes | yes |
| [S09](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2427138255-head-rgb-s09&camera=grip) | RGB / 13 | 15.1 | -111.6 | — | yes | yes |
| [S09](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgbd-s09&camera=grip) | RGB-D / 49 | 15.0 | -104.1 | — | yes | yes |
| [S09](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-2427138255-head-rgbd-s09&camera=grip) | RGB-D / 49, extra grip | 15.0 | -112.6 | — | yes | yes |
| [S12](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgb-s12&camera=grip) | RGB / 49 | 13.5 | 134.9 | -0.5 | no | no |
| [S12](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-1455550702-head-rgb-s12&camera=grip) | RGB / 13 | 15.6 | -83.5 | — | yes | yes |
| [S12](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgbd-s12&camera=grip) | RGB-D / 49 | 12.4 | 246.7 | 29.9 | part never cleared | no |
| [S12](http://100.122.29.80:8770/history?run=stock-hatch-preload-bq-1455550702-head-rgbd-s12&camera=grip) | RGB-D / 49, extra grip | 13.4 | 180.6 | -2.2 | no | no |
| [S15](http://100.122.29.80:8770/history?run=stock-noparttag-bb-748496053-head-rgb-s15&camera=grip) | RGB / 49 | — | — | — | no pinch | no |
| [S15](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-748496053-head-rgb-s15&camera=grip) | RGB / 13 | 13.0 | 148.5 | 21.0 | no | no |

A positive rear distance means part of the hatch was still over the shelf. Negative means the entire hatch was outside the front plane. A blank floor gap means the hatch no longer overlapped the shelf footprint. Small negative gaps include penetration in MuJoCo’s compliant contacts.

## What is worth changing

- **S12, bottom row.** In the 49-sign color run, the last loaded grip coincided with a shelf-edge contact just 0.01 mm behind the front. In the RGB-D extra-grip run it coincided with contact 36–63 mm inside the edge. The part was still 135 and 181 mm inside, respectively. A 10 mm lift of the recorded part pose would have left at least 6.4 and 7.1 mm beneath it until the last pinch. The observed minimum hand-to-overhead distances on those paths were 19.4 and 35.3 mm. This supports physically testing a 10 mm increase **only** on the bottom hatch withdrawal. A rigid offset cannot predict the regripped part’s future angle. The 13-sign color case maintained its grip to the end despite contact with the shelf.

- **S03, top row.** In the 49-sign RGB case the actual hand touched both the roof and the front crossmember. It lost the hatch with 57 mm below the part and 196 mm still inside the shelf. In the 13-sign case the pinch lasted until the hatch was 172 mm outside the shelf. More lift would increase overhead interference in the first run and would address the wrong location in the second.

- **S06 and S09, middle row.** Minimum clearances above the shelf during the four head-color withdrawals were 7.4–12.1 mm. The hands pulled outward 304–311 mm from first to last sample and retained the parts. Their terminal failures occurred during orientation or delivery.

- **S15, bottom row.** The 49-sign color run never obtained a pinch. In the 13-sign run the last opposed grip occurred with 21 mm below the part. By then the actual hand had moved 43 mm out, 49 mm sideways and less than 1 mm vertically. Review lateral tracking before applying the S12 hypothesis here.

## Arm tracking near the critical point

The numbers are in the rack frame. Negative x points out of the source rack. Arm lag is the estimated palm position at the seven issued joint targets minus its observed position, holding the robot base and other joints at their recorded positions. This measures actuator tracking separately from how far the held part followed the hand.

| Source | Camera / signs | Actual hand motion from start (x, y, z mm) | Actual pickup-face motion (x, y, z mm) | Commanded palm minus actual (x, y, z mm) |
|---|---|---:|---:|---:|
| S03 | RGB / 49 | -12, -35, +24 | +3, -41, +26 | -102, -11, +87 |
| S03 | RGB / 13 | -315, -19, +26 | -303, -10, +28 | +5, +12, +7 |
| S03 | RGB-D / 49 | -86, -37, +39 | -42, -39, +47 | -224, -87, -64 |
| S03 | RGB-D / 49, extra grip | -120, -32, +0 | -116, -51, -29 | -117, -68, +71 |
| S06 | RGB / 49 | -309, +6, +3 | -308, +9, -1 | +4, +8, +13 |
| S06 | RGB / 13 | -304, +10, +6 | -301, +12, +2 | +3, +8, +11 |
| S09 | RGB / 49 | -311, +11, +5 | -302, +23, +1 | +2, -2, +7 |
| S09 | RGB / 13 | -308, +20, +2 | -304, +26, -5 | +1, -4, +9 |
| S09 | RGB-D / 49 | -310, +10, +5 | -300, +20, +0 | +0, -2, +8 |
| S09 | RGB-D / 49, extra grip | -305, +3, +9 | -300, +5, +4 | +4, -1, +7 |
| S12 | RGB / 49 | -96, -8, -11 | -77, +2, -14 | -29, +4, -12 |
| S12 | RGB / 13 | -288, +26, -1 | -266, +54, -5 | +2, +2, +8 |
| S12 | RGB-D / 49 | +0, +0, +0 | +0, +0, +0 | -20, -202, +51 |
| S12 | RGB-D / 49, extra grip | -57, -25, -11 | -34, -26, -11 | -36, +21, +4 |
| S15 | RGB / 13 | -43, -49, +1 | -36, -29, -0 | -4, +34, -1 |

These measurements use the original scored trajectories at 50 Hz after the fact. Each run’s score and trajectory hashes and zero-error motor replay were checked. Each collidable hatch box was clipped to the footprint of the recorded shelf, roof and front overhead crossmember. The full robot’s right wrist and finger collision shapes were checked against the overhead surfaces. The controller never receives these reconstructed contacts, clearances, or part poses. The three RGB-D pairs are separate from the ten color-only full-rack cases.

[Physical test of the 10 mm change](lower-shelf-test/README.md) · [All measured values and source digests](summary.json)
