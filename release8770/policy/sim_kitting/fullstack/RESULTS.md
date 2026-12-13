# Compact rack experiments

Of 20 completed 15-part experiments on the RTX 5090, 0 filled every requested cell. The longest accepted sequence on that GPU was 2. The original B-pillar withdrawal passed 3 of 6 stock poses at the same robot start. The revised withdrawal passed 5 of 6 matched poses.

Each row is one uninterrupted operator order or test run. A placement requires grip, loaded walking, release and support in the requested cell. Each trace also records the final edge-on angle where available. Different development versions appear separately.

| Engine and gait | Experiment | Orders requested | Attempted | Placements accepted | Drops | Stop |
|---|---|---:|---:|---:|---:|---|
| NVIDIA GeForce RTX 5090 · sonic-aisle | [bpillar-200-0](results/compact-cuda/bpillar-200-0/summary.json) | 1 | 1 | 0 | 0 | fall |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [bpillar-200-1](results/compact-cuda/bpillar-200-1/summary.json) | 1 | 1 | 0 | 0 | fall |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [bpillar-200-3](results/compact-cuda/bpillar-200-3/summary.json) | 1 | 1 | 0 | 0 | fall |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [continuous-insertion-v4-door-seed3-1](results/compact-cuda/continuous-insertion-v4-door-seed3-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [continuous-withdrawal-v4-door-seed3-1](results/compact-cuda/continuous-withdrawal-v4-door-seed3-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [fitted-250hz-seed3-15](results/compact-cuda/fitted-250hz-seed3-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [fitted-500hz-seed3-3](results/compact-cuda/fitted-500hz-seed3-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [flange-500hz-hatch-seed0-3](results/compact-cuda/flange-500hz-hatch-seed0-3/summary.json) | 3 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [free-wrist-250hz-seed3-15](results/compact-cuda/free-wrist-250hz-seed3-15/summary.json) | 15 | 2 | 1 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [free-wrist-250hz-seed5-15](results/compact-cuda/free-wrist-250hz-seed5-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [guarded250-hatch3-3](results/compact-cuda/guarded250-hatch3-3/summary.json) | 3 | 1 | 0 | 0 | hatch seating not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [guided-v4-door-seed3-1](results/compact-cuda/guided-v4-door-seed3-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [guided250-seed3-15](results/compact-cuda/guided250-seed3-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [guided500-seed3-3](results/compact-cuda/guided500-seed3-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-first-v4-mixed-seed0-3](results/compact-cuda/hatch-first-v4-mixed-seed0-3/summary.json) | 3 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-nose-v4-seed0-1](results/compact-cuda/hatch-nose-v4-seed0-1/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-nose-v4-seed3-1](results/compact-cuda/hatch-nose-v4-seed3-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-preload-v4-seed0-1](results/compact-cuda/hatch-preload-v4-seed0-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-servo-v4-seed0-1](results/compact-cuda/hatch-servo-v4-seed0-1/summary.json) | 1 | 1 | 0 | 0 | localization lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [height-slot13-seed3](results/compact-cuda/height-slot13-seed3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [idle-stock-250hz-hybrid-seed0-15](results/compact-cuda/idle-stock-250hz-hybrid-seed0-15/summary.json) | 15 | 2 | 1 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [idle-stock-250hz-hybrid-seed0-single](results/compact-cuda/idle-stock-250hz-hybrid-seed0-single/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic | [initial-sonic-seed0-15](results/compact-cuda/initial-sonic-seed0-15/summary.json) | 15 | 1 | 0 | 0 | localization lost |
| NVIDIA GeForce RTX 5090 · unitree | [initial-unitree-seed0-15](results/compact-cuda/initial-unitree-seed0-15/summary.json) | 15 | 1 | 0 | 0 | localization lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [joint-roll-hybrid-hatch-first-seed1-3](results/compact-cuda/joint-roll-hybrid-hatch-first-seed1-3/summary.json) | 3 | 1 | 0 | 0 | load lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [joint-roll-hybrid-seed0-15](results/compact-cuda/joint-roll-hybrid-seed0-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [joint-roll-hybrid-seed2-3](results/compact-cuda/joint-roll-hybrid-seed2-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · unitree | [joint-roll-unitree-seed0-15](results/compact-cuda/joint-roll-unitree-seed0-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [loaded-departure-v4-door-left-ccw-731109](results/compact-cuda/loaded-departure-v4-door-left-ccw-731109/summary.json) | 1 | 1 | 0 | 0 | source part not visible |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [loaded-departure-v4-door-seed3-1](results/compact-cuda/loaded-departure-v4-door-seed3-1/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic | [markers-sonic-seed1-15](results/compact-cuda/markers-sonic-seed1-15/summary.json) | 15 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · unitree | [markers-unitree-seed1-15](results/compact-cuda/markers-unitree-seed1-15/summary.json) | 15 | 1 | 0 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [measured-lift-v4-door-seed3-1](results/compact-cuda/measured-lift-v4-door-seed3-1/summary.json) | 1 | 1 | 0 | 0 | load observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mixed-swept-v4-seed0-3](results/compact-cuda/mixed-swept-v4-seed0-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mixed-wrist-v4-hatch-seed0-1](results/compact-cuda/mixed-wrist-v4-hatch-seed0-1/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mixed-wrist-v4-seed0-3](results/compact-cuda/mixed-wrist-v4-seed0-3/summary.json) | 3 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mounted-guard-v4-seed3-3](results/compact-cuda/mounted-guard-v4-seed3-3/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [nose-clearance-v4-mixed-seed0-15](results/compact-cuda/nose-clearance-v4-mixed-seed0-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [nose-v4-mixed-seed0-3](results/compact-cuda/nose-v4-mixed-seed0-3/summary.json) | 3 | 1 | 0 | 0 | fall |
| NVIDIA GeForce RTX 5090 · unitree | [pilot-unitree-v4-seed3-3](results/compact-cuda/pilot-unitree-v4-seed3-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pilot-v4-guided-seed0-3](results/compact-cuda/pilot-v4-guided-seed0-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pilot-v4-guided-seed3-15](results/compact-cuda/pilot-v4-guided-seed3-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pilot250-seed3-15](results/compact-cuda/pilot250-seed3-15/summary.json) | 15 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pilot250-seed3-3](results/compact-cuda/pilot250-seed3-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pocket-hybrid-seed0-15](results/compact-cuda/pocket-hybrid-seed0-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic | [rails-sonic-seed0-15](results/compact-cuda/rails-sonic-seed0-15/summary.json) | 15 | 1 | 0 | 0 | source part not visible |
| NVIDIA GeForce RTX 5090 · unitree | [rails-unitree-seed0-15](results/compact-cuda/rails-unitree-seed0-15/summary.json) | 15 | 1 | 0 | 0 | orientation unobserved |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [realtime-validated-seed0-single](results/compact-cuda/realtime-validated-seed0-single/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [sensed-release-250hz-seed0-15](results/compact-cuda/sensed-release-250hz-seed0-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [sensed-release-500hz-hatch-seed0-3](results/compact-cuda/sensed-release-500hz-hatch-seed0-3/summary.json) | 3 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [shaped-pocket-250hz-hybrid-seed5-15](results/compact-cuda/shaped-pocket-250hz-hybrid-seed5-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [shaped-pocket-500hz-hatch-seed0-3](results/compact-cuda/shaped-pocket-500hz-hatch-seed0-3/summary.json) | 3 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [thumb-cover-v4-door-seed3-1](results/compact-cuda/thumb-cover-v4-door-seed3-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-0](results/compact-cuda/tier-0/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-1](results/compact-cuda/tier-1/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-12](results/compact-cuda/tier-12/summary.json) | 1 | 1 | 0 | 0 | lift not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-13](results/compact-cuda/tier-13/summary.json) | 1 | 1 | 0 | 0 | load lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-14](results/compact-cuda/tier-14/summary.json) | 1 | 1 | 0 | 0 | no pinch |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [tier-2](results/compact-cuda/tier-2/summary.json) | 1 | 1 | 0 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [upper-250hz-bpillar-seed3-1](results/compact-cuda/upper-250hz-bpillar-seed3-1/summary.json) | 1 | 1 | 0 | 0 | timeout |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [upper-dock145-first](results/compact-cuda/upper-dock145-first/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [wide-nose-v4-hatch-seed0-1](results/compact-cuda/wide-nose-v4-hatch-seed0-1/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [wide-nose-v4-mixed-seed0-3](results/compact-cuda/wide-nose-v4-mixed-seed0-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [optical-upright-before-guides-seed0](results/compact-native/optical-upright-before-guides-seed0/summary.json) | 3 | 2 | 1 | 0 | lift not verified |
| CPU · unitree | [b-pillar-v-channel-seed0](results/compact-native-runs/b-pillar-v-channel-seed0/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [back-door-pitched-grip-seed0](results/compact-native-runs/back-door-pitched-grip-seed0/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [back-door-plain-grip-seed0](results/compact-native-runs/back-door-plain-grip-seed0/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [bottom-tier-seed0](results/compact-native-runs/bottom-tier-seed0/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [calibrated-three-family-seed3](results/compact-native-runs/calibrated-three-family-seed3/summary.json) | 3 | 3 | 3 | 0 | finished |
| CPU · unitree | [compact-edge-0.045-0.025-0-3](results/compact-native-runs/compact-edge-0.045-0.025-0-3/summary.json) | 15 | 5 | 4 | 1 | dropped |
| CPU · unitree | [compact-edge-0.045-0.025-1-3](results/compact-native-runs/compact-edge-0.045-0.025-1-3/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [compact-edge-0.055-0.04-0-3](results/compact-native-runs/compact-edge-0.055-0.04-0-3/summary.json) | 15 | 5 | 4 | 0 | finished |
| CPU · unitree | [compact-edge-0.1-0.025-0-3](results/compact-native-runs/compact-edge-0.1-0.025-0-3/summary.json) | 15 | 5 | 4 | 1 | dropped |
| CPU · unitree | [compact-edge-0.105-0.04-1-3](results/compact-native-runs/compact-edge-0.105-0.04-1-3/summary.json) | 1 | 1 | 0 | 0 | finished |
| CPU · unitree | [compact-edge-0.14-0.0-1-3](results/compact-native-runs/compact-edge-0.14-0.0-1-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [compact-edge-0.145-0.025-0-3](results/compact-native-runs/compact-edge-0.145-0.025-0-3/summary.json) | 15 | 5 | 4 | 0 | finished |
| CPU · unitree | [compact-end-turn-17-15](results/compact-native-runs/compact-end-turn-17-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [compact-end-turn-3-15](results/compact-native-runs/compact-end-turn-3-15/summary.json) | 15 | 5 | 4 | 0 | finished |
| CPU · unitree | [compact-end-turn-5-15](results/compact-native-runs/compact-end-turn-5-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [compact-tierpose-0.14-0.0-0.16-10-10-3](results/compact-native-runs/compact-tierpose-0.14-0.0-0.16-10-10-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [compact-tierpose-0.15-0.0-0.15-3-4-3](results/compact-native-runs/compact-tierpose-0.15-0.0-0.15-3-4-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [compact-tierpose-0.18-0.08-0.15-13-13-0](results/compact-native-runs/compact-tierpose-0.18-0.08-0.15-13-13-0/summary.json) | 1 | 1 | 0 | 0 | finished |
| CPU · unitree | [compact-tierpose-0.2-0.08-0.13-1-1-3](results/compact-native-runs/compact-tierpose-0.2-0.08-0.13-1-1-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [compact-tierpose-0.28--0.06-0.14-1-1-3](results/compact-native-runs/compact-tierpose-0.28--0.06-0.14-1-1-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [compact-tierpose-0.3--0.06-0.175-10-10-3](results/compact-native-runs/compact-tierpose-0.3--0.06-0.175-10-10-3/summary.json) | 1 | 1 | 0 | 0 | load lost |
| CPU · unitree | [end-board-214-pilot-3-15](results/compact-native-runs/end-board-214-pilot-3-15/summary.json) | 15 | 5 | 4 | 0 | orientation not reached |
| CPU · unitree | [end-board-214-pilot-3-3](results/compact-native-runs/end-board-214-pilot-3-3/summary.json) | 3 | 3 | 3 | 0 | finished |
| CPU · unitree | [fixed-pilot-17-15](results/compact-native-runs/fixed-pilot-17-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [fixed-pilot-3-15](results/compact-native-runs/fixed-pilot-3-15/summary.json) | 15 | 5 | 4 | 0 | localization lost |
| CPU · unitree | [fixed-pilot-3-3](results/compact-native-runs/fixed-pilot-3-3/summary.json) | 3 | 3 | 3 | 0 | finished |
| CPU · unitree | [fixed-pilot-5-15](results/compact-native-runs/fixed-pilot-5-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [fixed-shipment-3-3](results/compact-native-runs/fixed-shipment-3-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [inclined-hatch-seed0](results/compact-native-runs/inclined-hatch-seed0/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [lengthwise-hatch-seed0](results/compact-native-runs/lengthwise-hatch-seed0/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [lengthwise-shipment-seed5](results/compact-native-runs/lengthwise-shipment-seed5/summary.json) | 15 | 3 | 2 | 1 | dropped |
| CPU · unitree | [mounted-forward-0-false-true](results/compact-native-runs/mounted-forward-0-false-true/summary.json) | 3 | 1 | 0 | 1 | dropped |
| CPU · unitree | [mounted-forward-3-false-false](results/compact-native-runs/mounted-forward-3-false-false/summary.json) | 3 | 1 | 0 | 0 | orientation unobserved |
| CPU · unitree | [mounted-forward-3-true-true](results/compact-native-runs/mounted-forward-3-true-true/summary.json) | 3 | 1 | 0 | 0 | orientation unobserved |
| CPU · unitree | [mounted-guard-0-false](results/compact-native-runs/mounted-guard-0-false/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| CPU · unitree | [mounted-guard-3-false](results/compact-native-runs/mounted-guard-3-false/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| CPU · unitree | [mounted-guard-3-true](results/compact-native-runs/mounted-guard-3-true/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| CPU · unitree | [mounted-nose-0-3-0](results/compact-native-runs/mounted-nose-0-3-0/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [mounted-nose-3-1-7](results/compact-native-runs/mounted-nose-3-1-7/summary.json) | 1 | 1 | 0 | 0 | finished |
| CPU · unitree | [mounted-nose-3-1-9](results/compact-native-runs/mounted-nose-3-1-9/summary.json) | 1 | 1 | 0 | 0 | finished |
| CPU · unitree | [mounted-nose-3-3-0](results/compact-native-runs/mounted-nose-3-3-0/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [mounted-pixel-b-pillar-seed3](results/compact-native-runs/mounted-pixel-b-pillar-seed3/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [mounted-three-0](results/compact-native-runs/mounted-three-0/summary.json) | 3 | 1 | 0 | 0 | orientation unobserved |
| CPU · unitree | [mounted-three-3](results/compact-native-runs/mounted-three-3/summary.json) | 3 | 1 | 0 | 0 | orientation unobserved |
| CPU · unitree | [mounted-top-false-3](results/compact-native-runs/mounted-top-false-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [mounted-top-true-0](results/compact-native-runs/mounted-top-true-0/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [mounted-top-true-3](results/compact-native-runs/mounted-top-true-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [mounted-visible-guarded-release-seed3](results/compact-native-runs/mounted-visible-guarded-release-seed3/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| CPU · unitree | [optical-grip-order-inserts-s17-n15](results/compact-native-runs/optical-grip-order-inserts-s17-n15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [optical-grip-order-inserts-s17-n3](results/compact-native-runs/optical-grip-order-inserts-s17-n3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [optical-grip-order-inserts-s3-n15](results/compact-native-runs/optical-grip-order-inserts-s3-n15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [optical-grip-order-inserts-s7-n3](results/compact-native-runs/optical-grip-order-inserts-s7-n3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [source-tray-flat-single-seed3](results/compact-native-runs/source-tray-flat-single-seed3/summary.json) | 1 | 1 | 0 | 0 | source part not visible |
| CPU · unitree | [source-tray-relief-full-seed3](results/compact-native-runs/source-tray-relief-full-seed3/summary.json) | 15 | 6 | 5 | 1 | dropped |
| CPU · unitree | [source-tray-relief-single-seed3](results/compact-native-runs/source-tray-relief-single-seed3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [stock-visible-29-3](results/compact-native-runs/stock-visible-29-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-3-15](results/compact-native-runs/stock-visible-3-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-3-3](results/compact-native-runs/stock-visible-3-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-41-3](results/compact-native-runs/stock-visible-41-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [stock-visible-7-15](results/compact-native-runs/stock-visible-7-15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-order-0-hbd](results/compact-native-runs/stock-visible-order-0-hbd/summary.json) | 3 | 1 | 0 | 1 | dropped |
| CPU · unitree | [stock-visible-order-15-bhd](results/compact-native-runs/stock-visible-order-15-bhd/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [stock-visible-order-3-bdh](results/compact-native-runs/stock-visible-order-3-bdh/summary.json) | 3 | 3 | 2 | 1 | dropped |
| CPU · unitree | [stock-visible-order-5-hbd](results/compact-native-runs/stock-visible-order-5-hbd/summary.json) | 3 | 1 | 0 | 1 | dropped |
| CPU · unitree | [stock-visible-order-9-dhb](results/compact-native-runs/stock-visible-order-9-dhb/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [stock-visible-rear-nest-hatch-seed0](results/compact-native-runs/stock-visible-rear-nest-hatch-seed0/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-tier-10-10-3](results/compact-native-runs/stock-visible-tier-10-10-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [stock-visible-tier-3-4-3](results/compact-native-runs/stock-visible-tier-3-4-3/summary.json) | 1 | 1 | 0 | 1 | dropped |
| CPU · unitree | [stock-visible-tier-4-5-3](results/compact-native-runs/stock-visible-tier-4-5-3/summary.json) | 1 | 1 | 1 | 0 | finished |
| CPU · unitree | [stock-visible-tier-5-9-3](results/compact-native-runs/stock-visible-tier-5-9-3/summary.json) | 1 | 1 | 0 | 0 | localization lost |
| CPU · unitree | [stock-visible-visual-seat-seed3](results/compact-native-runs/stock-visible-visual-seat-seed3/summary.json) | 3 | 3 | 2 | 1 | dropped |
| CPU · unitree | [top-tier-seed0](results/compact-native-runs/top-tier-seed0/summary.json) | 1 | 1 | 0 | 0 | finished |
| CPU · unitree | [unseen-50-3](results/compact-native-runs/unseen-50-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [unseen-51-3](results/compact-native-runs/unseen-51-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [unseen-52-3](results/compact-native-runs/unseen-52-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [unseen-53-3](results/compact-native-runs/unseen-53-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [unseen-54-3](results/compact-native-runs/unseen-54-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [unseen-55-3](results/compact-native-runs/unseen-55-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [unseen-56-3](results/compact-native-runs/unseen-56-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [unseen-57-3](results/compact-native-runs/unseen-57-3/summary.json) | 3 | 2 | 1 | 1 | dropped |
| CPU · unitree | [unseen-58-3](results/compact-native-runs/unseen-58-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [unseen-59-3](results/compact-native-runs/unseen-59-3/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [unseen-60-3](results/compact-native-runs/unseen-60-3/summary.json) | 3 | 2 | 1 | 0 | finished |
| CPU · unitree | [unseen-61-3](results/compact-native-runs/unseen-61-3/summary.json) | 3 | 1 | 0 | 1 | dropped |
| CPU · unitree | [unseen-62-15](results/compact-native-runs/unseen-62-15/summary.json) | 15 | 2 | 1 | 1 | dropped |
| CPU · unitree | [unseen-63-15](results/compact-native-runs/unseen-63-15/summary.json) | 15 | 2 | 1 | 1 | dropped |
| CPU · unitree | [unseen-64-15](results/compact-native-runs/unseen-64-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| CPU · unitree | [upper-docking-door-first-seed3](results/compact-native-runs/upper-docking-door-first-seed3/summary.json) | 15 | 5 | 4 | 1 | dropped |
| CPU · unitree | [upper-docking-pillar-hatch-seed3](results/compact-native-runs/upper-docking-pillar-hatch-seed3/summary.json) | 15 | 6 | 5 | 1 | dropped |
| CPU · unitree | [upper-docking-upper-first-seed3](results/compact-native-runs/upper-docking-upper-first-seed3/summary.json) | 15 | 6 | 5 | 0 | load lost |
| CPU · unitree | [web-channel-seed0-stock15](results/compact-native-runs/web-channel-seed0-stock15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [web-channel-seed13-stock15](results/compact-native-runs/web-channel-seed13-stock15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [web-channel-seed5-stock15](results/compact-native-runs/web-channel-seed5-stock15/summary.json) | 15 | 2 | 1 | 1 | dropped |
| CPU · unitree | [wider-dock-saddles-seed13-stock15](results/compact-native-runs/wider-dock-saddles-seed13-stock15/summary.json) | 15 | 2 | 1 | 0 | finished |
| CPU · unitree | [wider-dock-saddles-seed5-stock15](results/compact-native-runs/wider-dock-saddles-seed5-stock15/summary.json) | 15 | 2 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [clearance-shared-s08](results/compact-ui/clearance-shared-s08/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [door-station-seed3](results/compact-ui/door-station-seed3/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-shared-s09](results/compact-ui/hatch-shared-s09/summary.json) | 1 | 1 | 0 | 0 | load observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-station-relocalization](results/compact-ui/hatch-station-relocalization/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mixed-warp-web-guide](results/compact-ui/mixed-warp-web-guide/summary.json) | 3 | 3 | 2 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [mounted-station-three-seed3](results/compact-ui/mounted-station-three-seed3/summary.json) | 3 | 2 | 1 | 0 | hatch seating not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [s08-to-d08](results/compact-ui/s08-to-d08/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [shared-station-s08](results/compact-ui/shared-station-s08/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic | [sonic-seed5-three](results/compact-ui/sonic-seed5-three/summary.json) | 3 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [team-seed0-three-a](results/compact-ui/team-seed0-three-a/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [team-seed0-three-b](results/compact-ui/team-seed0-three-b/summary.json) | 3 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [timed-shipment-15](results/compact-ui/timed-shipment-15/summary.json) | 15 | 2 | 1 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-0](results/workstation-v4-s08/seed-0/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-1](results/workstation-v4-s08/seed-1/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-2](results/workstation-v4-s08/seed-2/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-3](results/workstation-v4-s08/seed-3/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-4](results/workstation-v4-s08/seed-4/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-5](results/workstation-v4-s08/seed-5/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-0](results/workstation-v4-clearance/seed-0/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-1](results/workstation-v4-clearance/seed-1/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-2](results/workstation-v4-clearance/seed-2/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-3](results/workstation-v4-clearance/seed-3/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-4](results/workstation-v4-clearance/seed-4/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [seed-5](results/workstation-v4-clearance/seed-5/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [door-left-ccw](results/crossed-poses/door-left-ccw/summary.json) | 1 | 1 | 0 | 0 | no pinch |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [door-left-cw](results/crossed-poses/door-left-cw/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [door-right-ccw](results/crossed-poses/door-right-ccw/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [door-right-cw](results/crossed-poses/door-right-cw/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-left-ccw](results/crossed-poses/hatch-left-ccw/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-left-cw](results/crossed-poses/hatch-left-cw/summary.json) | 1 | 1 | 0 | 0 | orientation not reached |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-right-ccw](results/crossed-poses/hatch-right-ccw/summary.json) | 1 | 1 | 0 | 0 | localization lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [hatch-right-cw](results/crossed-poses/hatch-right-cw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-left-ccw](results/crossed-poses/pillar-left-ccw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-left-cw](results/crossed-poses/pillar-left-cw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-right-ccw](results/crossed-poses/pillar-right-ccw/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-right-cw](results/crossed-poses/pillar-right-cw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [baseline-51](results/cycle-time/baseline-51/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [baseline-52](results/cycle-time/baseline-52/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [baseline-53](results/cycle-time/baseline-53/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [measured-51](results/cycle-time/measured-51/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [measured-52](results/cycle-time/measured-52/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [measured-53](results/cycle-time/measured-53/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-left-ccw](results/finger-exit/pillar-left-ccw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-left-cw](results/finger-exit/pillar-left-cw/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-right-ccw](results/finger-exit/pillar-right-ccw/summary.json) | 1 | 1 | 1 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [pillar-right-cw](results/finger-exit/pillar-right-cw/summary.json) | 1 | 1 | 0 | 0 | finished |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S01-D01](results/all-shelves/S01-D01/summary.json) | 1 | 1 | 0 | 0 | source observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S02-D02](results/all-shelves/S02-D02/summary.json) | 1 | 1 | 0 | 0 | source observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S03-D03](results/all-shelves/S03-D03/summary.json) | 1 | 1 | 0 | 0 | source observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S04-D05](results/all-shelves/S04-D05/summary.json) | 1 | 1 | 0 | 0 | source observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S05-D06](results/all-shelves/S05-D06/summary.json) | 1 | 1 | 0 | 0 | source observation missing |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S06-D10](results/all-shelves/S06-D10/summary.json) | 1 | 1 | 0 | 0 | hatch seating not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S07-D07](results/all-shelves/S07-D07/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S08-D08](results/all-shelves/S08-D08/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S09-D09](results/all-shelves/S09-D09/summary.json) | 1 | 1 | 0 | 0 | hatch seating not verified |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S10-D13](results/all-shelves/S10-D13/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S11-D11](results/all-shelves/S11-D11/summary.json) | 1 | 1 | 0 | 1 | dropped |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S12-D12](results/all-shelves/S12-D12/summary.json) | 1 | 1 | 0 | 0 | load lost |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S13-D04](results/all-shelves/S13-D04/summary.json) | 1 | 1 | 0 | 0 | no pinch |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S14-D14](results/all-shelves/S14-D14/summary.json) | 1 | 1 | 0 | 0 | no pinch |
| NVIDIA GeForce RTX 5090 · sonic-aisle | [S15-D15](results/all-shelves/S15-D15/summary.json) | 1 | 1 | 0 | 1 | dropped |

## Nissan measures

- Dropped parts / attempted transfers. Unattempted items are listed separately.
- Explicit assistance requests are recorded. A terminal stop also requires an operator to restart work. Pause/resume during the UI test is separate.
- Simulated seconds per accepted transfer. Elapsed_sim_s also includes unsuccessful attempts and travel.
- Zero new teleoperation or human-video episodes in these execution trials. SONIC and Unitree gait weights are pretrained. Engineering trial counts differ from training episodes.
- RTX 5090 executes Warp physics and Blender rendering. SONIC ONNX inference and control code run on the CPU of the same workstation. Edge-device inference has not been timed.

The floor and rack are fixed. Part dimensions, masses, friction, camera mounting and grasp features still need measurements from Nissan. Only the upright two-rack fixture appears in the table. The source and target each have five columns on three levels.

[Nissan KPI scorecard](NISSAN-KPIS.md) · [Per-run cycle times, inventory, orientation, hand contact and file hashes](results/batch-qualification.json) · [Navigation camera replay](results/compact-camera-coverage.json) · [Source docking camera check](results/compact-camera-source-docking.json) · [Station guide](README.md)
