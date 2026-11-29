# Two continuous 15-part orders with 13 rack tags

The G1 starts with all 15 parts at the source. After each placement it continues from its current pose. An operator request ends the order. Both setups use one head RGB camera, joint encoders, the IMU, and seven source-rack and six destination-rack tags. The part markings are the only treatment.

| Start | Markers on the parts | Placed / tried / ordered | Left untried | Dropped | Needed help | Elapsed |
|---|---|---:|---:|---:|---:|---:|
| 4196986951 | Raised + face markers | 1 / 2 / 15 | 13 | 0 | 1 | [70.53 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-4196986951-head-rgb-shipment&camera=grip) |
| 4196986951 | Face markers only | 0 / 1 / 15 | 14 | 0 | 1 | [37.82 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-4196986951-head-rgb-shipment&camera=grip) |
| 3420235617 | Raised + face markers | 0 / 1 / 15 | 14 | 1 | 1 | [44.98 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-3420235617-head-rgb-shipment&camera=grip) |
| 3420235617 | Face markers only | 0 / 1 / 15 | 14 | 1 | 1 | [44.98 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-3420235617-head-rgb-shipment&camera=grip) |

## Outcomes across both shipments

- **Raised + face markers.** 0/2 complete shipments, 1/3 attempted parts placed unaided, 1/3 dropped and 2/3 needed help. Successful cycles: S08 36.96 s. Time on unsuccessful attempts: S09 31.37 s, S08 44.98 s.
- **Face markers only.** 0/2 complete shipments, 0/2 attempted parts placed unaided, 1/2 dropped and 2/2 needed help. Successful cycles: none. Time on unsuccessful attempts: S08 37.82 s, S08 44.98 s.

Both physical runs of each layout use the same existing shipment seeds on a new optical configuration. The score and sensor-only replay files retain every attempted and unattempted unit. The i9-14900K ran vision and policy, with no new human-video, teleoperation or simulation training episodes. The RTX 5090 ran physics and rendered the cameras. All 32 camera views were verified through their final frames.

[Matched orders](protocol.json) · [Measured outcomes and sensor replays](pairs.json) · [Watch the shipments](http://100.122.29.80:8770/onboard?test=surface-orders#rack-tests)
