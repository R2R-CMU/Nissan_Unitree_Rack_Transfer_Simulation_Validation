# Common rack shipment

`common-cart-u` tests one 15-part work order with a single G1 and one physical cart. The robot carries each part with its right hand. The next source is selected after the preceding placement receives camera confirmation and the robot returns to the aisle. A request for help ends the shipment. The score records the remaining orders as unattempted.

| Part | What the head camera sees | Receiving fixture |
| --- | --- | --- |
| Left upper B-pillar | Five flat printed serial labels | Standard B-pillar supports |
| Upper hatch finisher | Printed serials and raised coloured marks | Shortened guides that clear the flange |
| Back-door finisher | Five flat printed labels, with the front label moved 8 mm sideways and 25 mm down | Two V-guides at 55 degrees |

There are five parts and five destination pockets for each family. A surveyed marker map, joint encoders and pelvis IMU are available in both camera settings. RGB-D adds range from the same head sensor. The controller receives no hidden part poses, contact reports or scoring outcomes. SONIC runs during the aisle crossing.

The two predeclared shipment seeds are 901009688 and 3039584005. Each runs once in head RGB and once in head RGB-D. Each pair has identical initial randomisation and geometry. The Blender presentation cameras remain outside the policy.

The frozen controller reproduced 2,019 B-pillar, 1,677 hatch and 1,853 back-door command cycles from earlier successful single-part runs. Replaying uses only timestamped camera inputs, joint encoders, IMU data, sensor calibration and the work order. These checks exercise the family dispatch. New full-order outcomes are written under `sim_kitting/fullstack/results/onboard/common-cart-u-<seed>-<profile>-shipment/`.

The immutable 5090 checkout is `~/.local/share/reel-to-real/onboard-frozen-common-u`. The integration patch records its changes from `onboard-frozen-door-m-guide`. Its source fingerprints and equal-scene hashes are in `qualification.json`. The queue runs one order at a time on an existing workstation lease and yields the GPU to interactive simulation. The workstation writes the current phase, score and recording status to `common-cart-u-live.json` beside the individual run folders.

| Start | Head camera | Parts attempted | Placed without help | Drops | Where the order stopped |
| --- | --- | ---: | ---: | ---: | --- |
| 901009688 | Colour | 2 | 1 | 1 | Lost its position during a second approach to the hatch |
| 901009688 | Colour and depth | 1 | 0 | 0 | Could not verify the B-pillar after setting it down correctly |
| 3039584005 | Colour | 1 | 0 | 0 | Could not confirm the B-pillar was in its hand |
| 3039584005 | Colour and depth | 2 | 1 | 1 | Dropped the hatch at the destination |

All four shipments required help. Of the six attempted transfers, two completed without help in 34.72 and 37.38 simulated seconds. Two parts dropped. The robot stopped with 54 of the 60 requested transfers untouched. Reported trial playback covers each order from start to stop. The seven 25 fps presentation views and the separate video of the policy's actual camera exposures match the scored trajectory. The four raw-sensor replays reproduced all 11,706 motor commands. Detailed scores and recording checksums are in `four-shipments.json`.

## B-pillar placement check

The first depth-camera shipment left the B-pillar supported in D08 with a 9.35 mm position error and a 1.99° orientation error. The robot asked for help because its successive estimates of the stationary part moved as the G1 stepped backward. The follow-up computes the part and rack poses in the same head-camera exposure. It keeps the same limits on placement, hand clearance and agreement between three successive observations.

The two Warp branches in `placement-check` began immediately before withdrawal from the same stored velocities, positions and recorded controller inputs. The original branch requested help at 44.003 s. With the revised measurement the G1 accepted the part at 41.022 s and started toward S09. The part stayed in D08 at 9.34 mm and 1.99° in both branches. The native CPU solver accepted both variants. See the five saved-image checks under `../onboard-head-vision/part-visibility/post-release` for two correctly placed pieces, two tilted pieces and one dropped piece. The full follow-up starts a fresh physics run from the original seed under `common-cart-v`. Its geometry and all 178 relocated asset references were checked against the original cart.
