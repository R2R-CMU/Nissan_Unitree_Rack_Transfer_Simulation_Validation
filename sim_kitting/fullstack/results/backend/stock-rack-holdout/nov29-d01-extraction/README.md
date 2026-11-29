# D01 back-door pickup

The G1 dropped both parts with the original controller and with a right-arm speed limit. On seed 351510092 the limited arm stopped flinging the part upward. It still lost its grip during extraction.

| Source → destination, start | Arm program | Last opposed grasp | Peak speed just after loss | Highest part center | Floor contact | Outcome |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| S01 → D01, 351510092 | Original | 14.04 s | 6.04 m/s | 2.071 m | 15.12 s | Help at 18.62 s |
| Same | Limited | 14.58 s | 1.02 m/s | 1.201 m | 15.08 s | Help at 18.40 s |
| S01 → D01, 3142304106 | Original | 14.24 s | 0.75 m/s | 1.186 m | 15.40 s | Help at 20.02 s |
| Same | Limited | 17.56 s | 0.82 m/s | 1.200 m | 18.14 s | Help at 20.02 s |

Speed is the highest displacement per 20 ms of recorded physics during the first 140 ms after the last thumb-and-opposing-finger contact. The four full-source trials used matched initial part and robot poses, the original rack and finger actuators, head RGB-D, joint encoders and IMU. All four failed to complete a transfer. There is no unaided cycle time to compare. Both new runs reproduced every actuator command from recorded sensors (921 and 1,002 updates). The RTX 5090 ran Warp and rendered camera frames. The i9-14900K ran the control policy. Its 95th-percentile update time was 18.84 and 11.73 ms. No training episodes were used. [Trial scores](full-orders.json)

## Arm command and hand motion

At 14.04 s in the original 351510092 trial, wrist pitch jumped 2.25 rad and shoulder roll 2.05 rad in one 20 ms motor update. The elbow encoder reached 31.9 rad/s within 40 ms. After the last opposed grasp, the part rose roughly 0.86 m before falling. The head-camera images show the shelf and its markers while the finger contacts fall outside the view. [Original head-camera frames](metrics/stock-pilot-am-351510092-head-rgbd-s01-head.jpg)

The tested controller limits right-arm targets to 1.5 rad/s and 8 rad/s² while withdrawing and carrying a back-door finisher. The original seven finger targets and gains remain in use. The bounded arm prevented the extreme motion on one full-source start. The other start shows no speed improvement and neither grip lasted. In a follow-up, the thumb and middle finger need to retain the flange as the wrist withdraws. [Limited head-camera frames](metrics/extraction-be-351510092-head-rgbd-s01-head.jpg) · [Original ejection recording](http://100.122.29.80:8770/history?run=stock-pilot-am-351510092-head-rgbd-s01&camera=grip&time=13) · [Speed-limited recording on the same start](http://100.122.29.80:8770/history?run=extraction-be-351510092-head-rgbd-s01&camera=grip&time=13) · [Second start](http://100.122.29.80:8770/history?run=extraction-be-3142304106-head-rgbd-s01&camera=grip&time=16)

## Matched physical continuation

A second comparison restored the same recorded plant and grasp just before extraction at 11.640 s. All 583 preceding sensor-to-command updates replayed exactly. Warp recomputed contacts independently after restoration. The original solver warm-start state was unavailable. The original controller lost its final opposing contact at 13.16 s, with a 3.99 m/s peak in the following 140 ms, and hit the floor at 13.44 s. The limited controller retained an opposing contact until 16.02 s, produced a 1.19 m/s peak after losing it and hit the floor at 16.76 s. Both needed help. The original continuation did not reproduce the original full-source upward ejection. These runs are excluded from the full-source score. [Original continuation](restored-stock-pilot-am.json) · [Limited continuation](restored-extraction-be.json)
