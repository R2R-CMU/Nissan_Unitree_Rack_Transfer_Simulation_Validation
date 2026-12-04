| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-noparttag-bb` | 30 | 3/30 (0.021, 0.265) | 3/30 (0.021, 0.265) | 15/30 (0.313, 0.687) | 27/30 | 0 | 5 | 41.0 (36.42–41.722, n=3) |
| candidate | `stock-armrate-bs` | 8 | 0/8 (0.0, 0.369) | 0/8 (0.0, 0.369) | 5/8 (0.245, 0.915) | 8/8 | 0 | 3 | None (None–None, n=0) |

| Arm | B-pillar | Back door | Hatch | dest bottom | dest middle | dest top |
|---|---|---|---|---|---|---|
| control | 2/10 seated, 2 unaided, 3 drops | 1/10 seated, 1 unaided, 6 drops | 0/10 seated, 0 unaided, 6 drops | 0/10 seated, 0 unaided, 6 drops | 3/10 seated, 3 unaided, 2 drops | 0/10 seated, 0 unaided, 7 drops |
| candidate | 0/3 seated, 0 unaided, 2 drops | 0/3 seated, 0 unaided, 3 drops | 0/2 seated, 0 unaided, 0 drops | – | 0/4 seated, 0 unaided, 3 drops | 0/4 seated, 0 unaided, 2 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-armrate-bs-245356490-head-rgb-s01` | S01→D01 | Back door | no | no | yes | load_observation_missing | 41.922 | 2576.1 | 98.78 | floor | extract |
| control | `stock-noparttag-bb-245356490-head-rgb-s01` | S01→D01 | Back door | no | no | yes | lift_unverified_by_camera | 12.0 | 2635.68 | 115.37 | source_rack | lift |
| control | `stock-noparttag-bb-1858507784-head-rgb-s01` | S01→D01 | Back door | no | no | yes | head_localization_lost | 72.027 | 1287.82 | 90.02 | floor | insert |
| candidate | `stock-armrate-bs-2673194143-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | load_observation_missing | 18.679 | 2369.19 | 143.58 | held | load_observation_missing |
| control | `stock-noparttag-bb-2673194143-head-rgb-s02` | S02→D02 | B-pillar | no | no | yes | sensor_execution_timeout | 120.001 | 1270.95 | 178.07 | floor | insert |
| control | `stock-noparttag-bb-4066879217-head-rgb-s02` | S02→D02 | B-pillar | no | no | yes | load_observation_missing | 18.659 | 2722.8 | 96.43 | floor | extract |
| candidate | `stock-armrate-bs-2763481563-head-rgb-s03` | S03→D03 | Hatch | no | no | no | load_observation_missing | 33.799 | 464.68 | 125.75 | held | load_observation_missing |
| control | `stock-noparttag-bb-2763481563-head-rgb-s03` | S03→D03 | Hatch | no | no | no | load_observation_missing | 18.679 | 2183.9 | 96.24 | source_rack | extract |
| control | `stock-noparttag-bb-4033597742-head-rgb-s03` | S03→D03 | Hatch | no | no | yes | load_observation_missing | 18.339 | 2488.48 | 26.96 | floor | extract |
| candidate | `stock-armrate-bs-1867881400-head-rgb-s04` | S04→D05 | Back door | no | no | yes | load_observation_missing | 32.279 | 1978.38 | 64.63 | source_rack | extract |
| control | `stock-noparttag-bb-1867881400-head-rgb-s04` | S04→D05 | Back door | no | no | yes | load_observation_missing | 18.659 | 2003.57 | 129.26 | source_rack | extract |
| control | `stock-noparttag-bb-3337154370-head-rgb-s04` | S04→D05 | Back door | no | no | yes | load_observation_missing | 18.819 | 2383.59 | 141.46 | floor | extract |
| candidate | `stock-armrate-bs-591278594-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | sensor_execution_timeout | 120.001 | 964.46 | 176.92 | floor | insert |
| control | `stock-noparttag-bb-591278594-head-rgb-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 36.42 | 21.72 | 8.22 | seated | open |
| control | `stock-noparttag-bb-2587744600-head-rgb-s05` | S05→D06 | B-pillar | no | no | no | head_localization_lost | 49.866 | 1355.11 | 95.59 | held | head_localization_lost |
| control | `stock-noparttag-bb-1906110255-head-rgb-s06` | S06→D10 | Hatch | no | no | yes | load_observation_missing | 18.519 | 7007.98 | 147.49 | floor | inspect_load |
| candidate | `stock-armrate-bs-2233174104-head-rgb-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 42.543 | 423.3 | 81.98 | held | open |
| control | `stock-noparttag-bb-2233174104-head-rgb-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 45.304 | 62.76 | 41.66 | target_rack | open |
| control | `stock-noparttag-bb-319880137-head-rgb-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 28.879 | 360.0 | 80.11 | held | load_observation_missing |
| candidate | `stock-armrate-bs-1738910657-head-rgb-s07` | S07→D07 | Back door | no | no | yes | load_observation_missing | 28.739 | 1478.5 | 133.15 | floor | carry |
| control | `stock-noparttag-bb-1738910657-head-rgb-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.002 | 21.72 | 18.49 | seated | open |
| candidate | `stock-armrate-bs-107223229-head-rgb-s08` | S08→D08 | B-pillar | no | no | yes | placement_unverified_by_camera | 38.661 | 983.37 | 102.41 | floor | open |
| control | `stock-noparttag-bb-107223229-head-rgb-s08` | S08→D08 | B-pillar | no | no | no | imu_tilt_limit | 19.499 | 855.94 | 78.28 | held | imu_tilt_limit |
| control | `stock-noparttag-bb-3730993036-head-rgb-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 41.722 | 10.35 | 2.17 | seated | open |
| control | `stock-noparttag-bb-532308265-head-rgb-s09` | S09→D09 | Hatch | no | no | no | orientation_unobserved | 32.779 | 385.68 | 32.01 | held | orientation_unobserved |
| control | `stock-noparttag-bb-3653619825-head-rgb-s09` | S09→D09 | Hatch | no | no | yes | placement_unverified_by_camera | 41.862 | 910.52 | 137.78 | floor | open |
| control | `stock-noparttag-bb-1305559184-head-rgb-s10` | S10→D13 | Back door | no | no | yes | placement_unverified_by_camera | 39.141 | 84.07 | 55.88 | target_rack | insert |
| control | `stock-noparttag-bb-3295031394-head-rgb-s10` | S10→D13 | Back door | no | no | yes | placement_unverified_by_camera | 39.181 | 708.94 | 91.48 | floor | insert |
| control | `stock-noparttag-bb-3002212052-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 18.379 | 2656.54 | 123.59 | source_rack | extract |
| control | `stock-noparttag-bb-3281468078-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 19.019 | 2649.92 | 107.86 | held | load_observation_missing |
| control | `stock-noparttag-bb-2676498532-head-rgb-s12` | S12→D12 | Hatch | no | no | yes | load_observation_missing | 18.539 | 2411.0 | 109.28 | free | extract |
| control | `stock-noparttag-bb-3395915536-head-rgb-s12` | S12→D12 | Hatch | no | no | no | load_observation_missing | 18.619 | 2463.17 | 125.29 | source_rack | lift |
| control | `stock-noparttag-bb-3194225042-head-rgb-s13` | S13→D04 | Back door | no | no | no | no_pinch | 24.919 | 2135.97 | 161.27 | source_rack | close |
| control | `stock-noparttag-bb-3214802505-head-rgb-s13` | S13→D04 | Back door | no | no | no | source_observation_missing | 18.799 | 2208.38 | 109.27 | source_rack | close |
| control | `stock-noparttag-bb-2894002710-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | source_observation_missing | 18.039 | 1824.73 | 95.9 | source_rack | close |
| control | `stock-noparttag-bb-4080588221-head-rgb-s14` | S14→D14 | B-pillar | no | no | yes | placement_unverified_by_camera | 36.94 | 55.66 | 115.67 | target_rack | insert |
| control | `stock-noparttag-bb-3376223352-head-rgb-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 35.02 | 641.72 | 145.22 | floor | insert |
| control | `stock-noparttag-bb-3741341815-head-rgb-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 36.8 | 639.08 | 94.43 | floor | insert |
