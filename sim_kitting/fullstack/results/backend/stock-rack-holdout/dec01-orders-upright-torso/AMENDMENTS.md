# Amendments to dec01-orders-upright-torso

## 2026-12-01 15:42 EST — relaunch of orders that crashed at start-up

Eight order launches exited with return code 1 before any simulation step, with `Warp CUDA error 2: out of memory` in the worker logs (another user's jobs held 29-31 of the GPU's 32.6 GB). Each left a folder containing only `scene.xml`, `progress.json` (0 simulated seconds) and a lock file. Per the registered analysis rule ("a crash at start-up is relaunched once and logged") those folders were renamed with the suffix `.crashed-start` and kept, and the same cases are relaunched with the same seeds, cohorts and runner. No order that produced any simulation is rerun.

- control, order 4: `stock-carryon3-dx-1125238803-head-wrist-rgbd-shipment`
- control, order 7: `stock-carryon3-dx-1970525394-head-wrist-rgbd-shipment`
- control, order 8: `stock-carryon3-dx-2420437181-head-wrist-rgbd-shipment`
- upright_a, order 5: `stock-upright4-es-1680253504-head-wrist-rgbd-shipment`
- upright_a, order 7: `stock-upright4-es-1970525394-head-wrist-rgbd-shipment`
- upright_a, order 8: `stock-upright4-es-2420437181-head-wrist-rgbd-shipment`
- upright_b, order 7: `stock-upright3-er-1970525394-head-wrist-rgbd-shipment`
- upright_b, order 8: `stock-upright3-er-2420437181-head-wrist-rgbd-shipment`

