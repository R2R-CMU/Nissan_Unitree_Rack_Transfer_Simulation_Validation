# Moving one rack sign during the D08 carry

The revised eight-sign layout seated 1/2 parts and completed 1/2 transfers unaided. The original eight completed 1/2, and the 13-sign layout completed 2/2. These are two matched starts of the same left B-pillar.

The only change was to exchange two signs at the receiving rack. Sign 198 was an 85 mm square on the front face, centered 460 mm above the floor. Sign 344 is a 42 mm square on an existing horizontal surface, centered 566 mm above the floor. The racks kept the same collision geometry. Each workpiece kept four small face dots and its end-face paint. The controller used one head RGB camera, joint encoders and the IMU.

## Why these two positions

The original eight-sign robot last saw sign 199 at 19.82 s. It then lost sight of every sign until it stopped at 26.22 s. The same-start 13-sign robot saw 344 next to 199 at 19.68 s and 19.82 s, and saw it again at 20.38 s. The two walks had begun to diverge, so these observations motivated a physical test. They could not establish what sign 344 would have looked like from the failed robot's position.

On the design run's original 13-sign images, replacing 198 was the only choice that preserved at least one sign in every frame already covered by the original eight. The original G1 head images were 640 × 360 pixels with a 42° vertical field of view. The detector used the original pixel values. To test whether those detections supported a pose estimate, we also replayed the recorded camera calibration and IMU packets through the normal localization code.

![Original head-camera images during the sign handoff](carry-head-views.jpg)

## Full rack transfers

| Seed | Layout | Seated | Unaided | Drop | Help | Time to outcome | Recording |
|---|---|---:|---:|---:|---:|---:|---|
| 2554518947 | 13 signs | 1 | 1 | 0 | 0 | 34.679 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Original eight | 0 | 0 | 0 | 1 | 26.219 s | [head localization lost](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2554518947-head-rgb-s08&camera=policy-head) |
| 2554518947 | Revised eight | 1 | 1 | 0 | 0 | 39.361 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-swap-bq-2554518947-head-rgb-s08&camera=policy-head) |
| 2071254244 | 13 signs | 1 | 1 | 0 | 0 | 39.581 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Original eight | 1 | 1 | 0 | 0 | 34.740 s | [released part seen in requested pocket](http://100.122.29.80:8770/history?run=stock-face-eight-bp-2071254244-head-rgb-s08&camera=policy-head) |
| 2071254244 | Revised eight | 0 | 0 | 0 | 1 | 31.538 s | [orientation unobserved](http://100.122.29.80:8770/history?run=stock-face-swap-bq-2071254244-head-rgb-s08&camera=policy-head) |

Over the two recorded attempts, unaided transfers per active simulated minute were 1.62 with 13 signs, 0.98 with original eight, 0.85 with revised eight. This rate includes time spent on failed attempts and excludes resetting the workcell or waiting for an operator.

The revised layout recovered the development start, but the G1 stopped before inserting the part on the regression start. It could still see a rack sign in 37 of the final 37 images. The controller checked 21 distinct exposures and could not confirm the held part's orientation. Keep the 13-sign reference for the next evaluation.

## Camera measurements

| Frozen 13-sign recording | Estimates using original eight | Estimates using revised eight | Frames with two or more signs, original → revised |
|---|---:|---:|---:|
| 2554518947 | 255/259 | 255/259 | 149 → 150 |
| 2071254244 | 295/300 | 294/300 | 192 → 190 |

During the revised robot's carry on seed 2554518947, the actual head camera decoded sign 344 in 41 of 75 exposures. The first and last sightings occurred at 18.92 and 25.28 s.

During the revised robot's carry on seed 2071254244, the actual head camera decoded sign 344 in 51 of 90 exposures. The first and last sightings occurred at 20.92 and 27.72 s.

The failed start informed the choice of sign. The second start tests for a regression. A second independently drawn set of starts would be needed to estimate a success rate or separate the treatment from run-to-run physics variation.

Offline estimates used exactly the same camera exposures and IMU samples for both maps. The full orders in the first table used real MuJoCo Warp dynamics with the altered signs installed. A failure's time to outcome is not a successful cycle time.

All six records contain their complete head-camera footage and seven synchronized observer views. Every motor command was reproduced from recorded onboard inputs. The RTX 5090 ran physics and camera rendering. The i9-14900K ran the policy. New training episodes were zero.

[Predeclared test](protocol.json) · [Raw design images and detections](raw-pixels.json) · [Revised sign detections](swapped-raw-pixels.json) · [Physical scores and verified films](results.json)
