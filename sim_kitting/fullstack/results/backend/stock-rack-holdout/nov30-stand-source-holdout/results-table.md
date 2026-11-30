| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-clearview-cf` | 60 | 21/60 (0.231, 0.484) | 7/60 (0.048, 0.226) | 13/60 (0.121, 0.342) | 53/60 | 14 | 17 | 36.62 (33.939–39.101, n=7) |
| candidate | `stock-standsource-cj` | 60 | 17/60 (0.175, 0.414) | 4/60 (0.018, 0.162) | 18/60 (0.188, 0.432) | 56/60 | 13 | 13 | 37.48 (34.279–42.663, n=4) |

| Arm | B-pillar | Back door | Hatch | dest bottom | dest middle | dest top |
|---|---|---|---|---|---|---|
| control | 8/20 seated, 6 unaided, 4 drops | 2/20 seated, 1 unaided, 8 drops | 11/20 seated, 0 unaided, 1 drops | 6/20 seated, 4 unaided, 5 drops | 10/20 seated, 3 unaided, 3 drops | 5/20 seated, 0 unaided, 5 drops |
| candidate | 2/20 seated, 1 unaided, 8 drops | 5/20 seated, 2 unaided, 6 drops | 10/20 seated, 1 unaided, 4 drops | 1/20 seated, 1 unaided, 7 drops | 10/20 seated, 3 unaided, 5 drops | 6/20 seated, 0 unaided, 6 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-standsource-cj-1552134449-head-rgb-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 40.182 | 463.78 | 75.78 | held | load_observation_missing |
| control | `stock-clearview-cf-1552134449-head-rgb-s01` | S01→D01 | Back door | no | no | no | source_observation_missing | 17.479 | 2652.47 | 156.59 | source_rack | retry_open |
| candidate | `stock-standsource-cj-2051868456-head-rgb-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 54.267 | 3.93 | 4.05 | seated | open |
| control | `stock-clearview-cf-2051868456-head-rgb-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 33.379 | 2576.44 | 150.7 | source_rack | extract |
| candidate | `stock-standsource-cj-2064667553-head-rgb-s01` | S01→D01 | Back door | no | no | no | camera_timeout_load_observation_missing | 30.459 | 463.07 | 87.92 | held | camera_timeout_load_observation_missing |
| control | `stock-clearview-cf-2064667553-head-rgb-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 61.03 | 12.52 | 2.98 | seated | open |
| candidate | `stock-standsource-cj-2658473239-head-rgb-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 70.208 | 22.04 | 10.38 | seated | open |
| control | `stock-clearview-cf-2658473239-head-rgb-s01` | S01→D01 | Back door | no | no | no | lift_unverified_by_camera | 13.2 | 2623.36 | 115.74 | source_rack | lift |
| candidate | `stock-standsource-cj-1070016844-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | head_localization_lost | 34.339 | 1154.07 | 84.49 | held | head_localization_lost |
| control | `stock-clearview-cf-1070016844-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | orientation_unobserved | 27.619 | 417.2 | 16.33 | held | orientation_unobserved |
| candidate | `stock-standsource-cj-2599911168-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | load_observation_missing | 34.519 | 482.58 | 80.82 | held | load_observation_missing |
| control | `stock-clearview-cf-2599911168-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | orientation_unobserved | 27.219 | 417.84 | 22.7 | held | orientation_unobserved |
| candidate | `stock-standsource-cj-2659586160-head-rgb-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 52.587 | 1224.46 | 117.49 | floor | insert |
| control | `stock-clearview-cf-2659586160-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | load_observation_missing | 29.659 | 578.43 | 126.91 | held | load_observation_missing |
| candidate | `stock-standsource-cj-2923604933-head-rgb-s02` | S02→D02 | B-pillar | no | no | yes | orientation_unobserved | 31.338 | 1292.98 | 129.14 | floor | orient_payload |
| control | `stock-clearview-cf-2923604933-head-rgb-s02` | S02→D02 | B-pillar | no | no | no | load_observation_missing | 44.884 | 492.61 | 98.2 | held | load_observation_missing |
| candidate | `stock-standsource-cj-738178294-head-rgb-s03` | S03→D03 | Hatch | no | no | no | load_observation_missing | 26.219 | 603.18 | 125.75 | held | load_observation_missing |
| control | `stock-clearview-cf-738178294-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 43.563 | 25.06 | 5.92 | seated | open |
| candidate | `stock-standsource-cj-972797385-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.042 | 13.33 | 3.75 | seated | open |
| control | `stock-clearview-cf-972797385-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 37.921 | 32.9 | 8.53 | seated | open |
| candidate | `stock-standsource-cj-2378241738-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.743 | 12.12 | 3.68 | seated | open |
| control | `stock-clearview-cf-2378241738-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.123 | 9.72 | 2.42 | seated | open |
| candidate | `stock-standsource-cj-3908875015-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 43.083 | 10.14 | 0.39 | seated | open |
| control | `stock-clearview-cf-3908875015-head-rgb-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.623 | 19.44 | 0.9 | seated | open |
| candidate | `stock-standsource-cj-1425704209-head-rgb-s04` | S04→D05 | Back door | no | no | no | sensor_execution_timeout | 120.001 | 92.58 | 51.67 | held | sensor_execution_timeout |
| control | `stock-clearview-cf-1425704209-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 50.166 | 1418.07 | 157.77 | floor | insert |
| candidate | `stock-standsource-cj-1924959955-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 49.846 | 1242.52 | 148.43 | floor | insert |
| control | `stock-clearview-cf-1924959955-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 54.688 | 1380.64 | 161.01 | floor | insert |
| candidate | `stock-standsource-cj-3747170912-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 69.668 | 1295.07 | 122.25 | floor | insert |
| control | `stock-clearview-cf-3747170912-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 54.227 | 1273.8 | 61.72 | floor | insert |
| candidate | `stock-standsource-cj-4121090574-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 49.285 | 1277.05 | 92.56 | floor | open |
| control | `stock-clearview-cf-4121090574-head-rgb-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 59.83 | 1265.03 | 100.17 | free | insert |
| candidate | `stock-standsource-cj-1136180393-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 44.283 | 924.33 | 176.95 | floor | open |
| control | `stock-clearview-cf-1136180393-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 57.389 | 1158.33 | 174.08 | floor | open |
| candidate | `stock-standsource-cj-1455131578-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 37.561 | 322.69 | 169.98 | target_rack | open |
| control | `stock-clearview-cf-1455131578-head-rgb-s05` | S05→D06 | B-pillar | yes | no | no | placement_unverified_by_camera | 37.02 | 18.79 | 4.27 | seated | open |
| candidate | `stock-standsource-cj-1979787518-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | head_localization_lost | 56.768 | 1496.99 | 90.67 | floor | carry |
| control | `stock-clearview-cf-1979787518-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 47.725 | 984.47 | 90.48 | floor | open |
| candidate | `stock-standsource-cj-3022591328-head-rgb-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 38.161 | 1064.87 | 116.91 | floor | open |
| control | `stock-clearview-cf-3022591328-head-rgb-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 33.939 | 18.75 | 3.98 | seated | open |
| candidate | `stock-standsource-cj-2031815320-head-rgb-s06` | S06→D10 | Hatch | yes | yes | no | placed | 42.663 | 24.32 | 2.56 | seated | open |
| control | `stock-clearview-cf-2031815320-head-rgb-s06` | S06→D10 | Hatch | no | no | no | orientation_unobserved | 32.218 | 353.28 | 32.8 | held | orientation_unobserved |
| candidate | `stock-standsource-cj-2704168639-head-rgb-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 49.626 | 22.91 | 2.57 | seated | open |
| control | `stock-clearview-cf-2704168639-head-rgb-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 47.265 | 14.93 | 5.23 | seated | open |
| candidate | `stock-standsource-cj-2926550125-head-rgb-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 48.065 | 21.08 | 5.82 | seated | open |
| control | `stock-clearview-cf-2926550125-head-rgb-s06` | S06→D10 | Hatch | no | no | no | camera_timeout_load_observation_missing | 31.878 | 396.47 | 129.23 | held | camera_timeout_load_observation_missing |
| candidate | `stock-standsource-cj-3447226632-head-rgb-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 46.444 | 42.34 | 2.43 | seated | open |
| control | `stock-clearview-cf-3447226632-head-rgb-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 48.845 | 15.82 | 3.47 | seated | open |
| candidate | `stock-standsource-cj-1618228183-head-rgb-s07` | S07→D07 | Back door | yes | yes | no | placed | 39.081 | 4.75 | 3.84 | seated | open |
| control | `stock-clearview-cf-1618228183-head-rgb-s07` | S07→D07 | Back door | no | no | yes | head_localization_lost | 38.081 | 1338.48 | 119.03 | free | carry |
| candidate | `stock-standsource-cj-3307775380-head-rgb-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 41.302 | 66.31 | 34.92 | target_rack | open |
| control | `stock-clearview-cf-3307775380-head-rgb-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 45.224 | 73.3 | 29.18 | target_rack | open |
| candidate | `stock-standsource-cj-3858646613-head-rgb-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 42.263 | 54.17 | 27.06 | target_rack | open |
| control | `stock-clearview-cf-3858646613-head-rgb-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 30.778 | 511.78 | 98.97 | held | load_observation_missing |
| candidate | `stock-standsource-cj-4136478990-head-rgb-s07` | S07→D07 | Back door | no | no | yes | placement_unverified_by_camera | 47.545 | 940.68 | 112.78 | floor | insert |
| control | `stock-clearview-cf-4136478990-head-rgb-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 40.482 | 325.48 | 99.36 | held | load_observation_missing |
| candidate | `stock-standsource-cj-435872046-head-rgb-s08` | S08→D08 | B-pillar | no | no | no | orientation_unobserved | 33.219 | 473.9 | 24.94 | held | orientation_unobserved |
| control | `stock-clearview-cf-435872046-head-rgb-s08` | S08→D08 | B-pillar | no | no | no | orientation_unobserved | 30.479 | 424.51 | 23.35 | held | orientation_unobserved |
| candidate | `stock-standsource-cj-568141736-head-rgb-s08` | S08→D08 | B-pillar | yes | no | no | placement_unverified_by_camera | 37.741 | 16.52 | 2.57 | seated | open |
| control | `stock-clearview-cf-568141736-head-rgb-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 37.14 | 4.58 | 2.85 | seated | open |
| candidate | `stock-standsource-cj-1729620808-head-rgb-s08` | S08→D08 | B-pillar | no | no | no | placement_unverified_by_camera | 39.221 | 85.24 | 37.32 | target_rack | open |
| control | `stock-clearview-cf-1729620808-head-rgb-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 34.72 | 2.06 | 2.46 | seated | open |
| candidate | `stock-standsource-cj-2856688439-head-rgb-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 35.88 | 3.54 | 3.22 | seated | open |
| control | `stock-clearview-cf-2856688439-head-rgb-s08` | S08→D08 | B-pillar | yes | no | no | placement_unverified_by_camera | 37.781 | 16.71 | 3.01 | seated | open |
| candidate | `stock-standsource-cj-1046788111-head-rgb-s09` | S09→D09 | Hatch | no | no | no | imu_tilt_limit | 18.659 | 587.04 | 144.79 | target_rack | carry |
| control | `stock-clearview-cf-1046788111-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 43.923 | 9.82 | 6.75 | seated | open |
| candidate | `stock-standsource-cj-2144311613-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 36.8 | 7.98 | 1.37 | seated | open |
| control | `stock-clearview-cf-2144311613-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 37.821 | 11.55 | 5.45 | seated | open |
| candidate | `stock-standsource-cj-2777972976-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 37.961 | 10.95 | 2.93 | seated | open |
| control | `stock-clearview-cf-2777972976-head-rgb-s09` | S09→D09 | Hatch | no | no | no | orientation_unobserved | 29.279 | 386.73 | 32.45 | held | orientation_unobserved |
| candidate | `stock-standsource-cj-4075797599-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 38.261 | 20.17 | 0.66 | seated | open |
| control | `stock-clearview-cf-4075797599-head-rgb-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 36.26 | 2.64 | 0.54 | seated | open |
| candidate | `stock-standsource-cj-1352245597-head-rgb-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 37.501 | 39.07 | 22.24 | target_rack | open |
| control | `stock-clearview-cf-1352245597-head-rgb-s10` | S10→D13 | Back door | no | no | yes | load_observation_missing | 19.179 | 1462.54 | 88.81 | free | extract |
| candidate | `stock-standsource-cj-2362036324-head-rgb-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 38.421 | 56.97 | 26.59 | target_rack | open |
| control | `stock-clearview-cf-2362036324-head-rgb-s10` | S10→D13 | Back door | no | no | yes | placement_unverified_by_camera | 60.63 | 81.03 | 48.82 | target_rack | open |
| candidate | `stock-standsource-cj-2505829819-head-rgb-s10` | S10→D13 | Back door | yes | yes | no | placed | 34.279 | 8.04 | 9.36 | seated | open |
| control | `stock-clearview-cf-2505829819-head-rgb-s10` | S10→D13 | Back door | yes | yes | no | placed | 36.62 | 12.65 | 10.72 | seated | open |
| candidate | `stock-standsource-cj-4290731587-head-rgb-s10` | S10→D13 | Back door | no | no | yes | placement_unverified_by_camera | 36.56 | 86.27 | 82.16 | target_rack | open |
| control | `stock-clearview-cf-4290731587-head-rgb-s10` | S10→D13 | Back door | no | no | no | load_observation_missing | 21.339 | 474.69 | 98.14 | held | load_observation_missing |
| candidate | `stock-standsource-cj-596555976-head-rgb-s11` | S11→D11 | B-pillar | no | no | yes | load_observation_missing | 40.002 | 780.65 | 140.33 | floor | carry |
| control | `stock-clearview-cf-596555976-head-rgb-s11` | S11→D11 | B-pillar | no | no | yes | sensor_execution_timeout | 120.001 | 988.73 | 178.56 | floor | carry |
| candidate | `stock-standsource-cj-1748740621-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 41.362 | 573.26 | 169.34 | held | load_observation_missing |
| control | `stock-clearview-cf-1748740621-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 30.099 | 512.13 | 137.84 | held | load_observation_missing |
| candidate | `stock-standsource-cj-3984623949-head-rgb-s11` | S11→D11 | B-pillar | no | no | yes | source_observation_missing | 18.219 | 2691.5 | 127.63 | floor | close |
| control | `stock-clearview-cf-3984623949-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 33.939 | 595.24 | 122.72 | held | load_observation_missing |
| candidate | `stock-standsource-cj-4255535240-head-rgb-s11` | S11→D11 | B-pillar | no | no | no | source_observation_missing | 17.859 | 2672.57 | 131.86 | source_rack | retry_open |
| control | `stock-clearview-cf-4255535240-head-rgb-s11` | S11→D11 | B-pillar | no | no | yes | load_observation_missing | 37.681 | 2128.05 | 90.1 | floor | carry |
| candidate | `stock-standsource-cj-688903395-head-rgb-s12` | S12→D12 | Hatch | no | no | yes | head_localization_lost | 44.143 | 1037.53 | 115.96 | floor | carry |
| control | `stock-clearview-cf-688903395-head-rgb-s12` | S12→D12 | Hatch | no | no | no | load_observation_missing | 32.359 | 651.77 | 102.4 | held | load_observation_missing |
| candidate | `stock-standsource-cj-2939845440-head-rgb-s12` | S12→D12 | Hatch | no | no | yes | sensor_execution_timeout | 120.001 | 712.27 | 54.57 | floor | preinsert |
| control | `stock-clearview-cf-2939845440-head-rgb-s12` | S12→D12 | Hatch | yes | no | no | placement_unverified_by_camera | 42.503 | 25.49 | 7.67 | seated | open |
| candidate | `stock-standsource-cj-3707640020-head-rgb-s12` | S12→D12 | Hatch | no | no | no | camera_timeout_source_observation_missing | 21.199 | 2323.24 | 100.03 | source_rack | None |
| control | `stock-clearview-cf-3707640020-head-rgb-s12` | S12→D12 | Hatch | no | no | no | imu_tilt_limit | 23.559 | 1548.41 | 134.96 | held | imu_tilt_limit |
| candidate | `stock-standsource-cj-4025843098-head-rgb-s12` | S12→D12 | Hatch | no | no | yes | head_localization_lost | 31.918 | 2275.73 | 92.6 | floor | carry |
| control | `stock-clearview-cf-4025843098-head-rgb-s12` | S12→D12 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 114.89 | 109.71 | target_rack | insert |
| candidate | `stock-standsource-cj-795094890-head-rgb-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 29.339 | 503.0 | 105.96 | held | load_observation_missing |
| control | `stock-clearview-cf-795094890-head-rgb-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 32.779 | 2129.47 | 129.0 | source_rack | extract |
| candidate | `stock-standsource-cj-1208113908-head-rgb-s13` | S13→D04 | Back door | no | no | yes | orientation_unobserved | 35.52 | 1248.25 | 112.99 | floor | orient_payload |
| control | `stock-clearview-cf-1208113908-head-rgb-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 32.138 | 2131.72 | 69.21 | source_rack | extract |
| candidate | `stock-standsource-cj-3217122483-head-rgb-s13` | S13→D04 | Back door | yes | no | no | placement_unverified_by_camera | 53.187 | 15.86 | 4.54 | seated | open |
| control | `stock-clearview-cf-3217122483-head-rgb-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 32.459 | 1385.74 | 112.22 | floor | carry |
| candidate | `stock-standsource-cj-3380208181-head-rgb-s13` | S13→D04 | Back door | no | no | no | orientation_not_reached | 42.963 | 503.39 | 16.36 | held | orientation_not_reached |
| control | `stock-clearview-cf-3380208181-head-rgb-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.439 | 2187.79 | 112.35 | source_rack | extract |
| candidate | `stock-standsource-cj-1456899710-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | source_observation_missing | 31.078 | 1860.75 | 117.94 | source_rack | None |
| control | `stock-clearview-cf-1456899710-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | load_observation_missing | 18.579 | 1865.14 | 113.52 | source_rack | lift |
| candidate | `stock-standsource-cj-2649595756-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 39.021 | 68.3 | 47.99 | target_rack | open |
| control | `stock-clearview-cf-2649595756-head-rgb-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.08 | 8.7 | 3.19 | seated | open |
| candidate | `stock-standsource-cj-3925131555-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 40.222 | 31.22 | 37.39 | target_rack | open |
| control | `stock-clearview-cf-3925131555-head-rgb-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 39.101 | 16.79 | 1.44 | seated | open |
| candidate | `stock-standsource-cj-4065985772-head-rgb-s14` | S14→D14 | B-pillar | no | no | no | source_observation_missing | 21.059 | 1896.25 | 145.21 | source_rack | retry_open |
| control | `stock-clearview-cf-4065985772-head-rgb-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 36.68 | 12.89 | 2.12 | seated | open |
| candidate | `stock-standsource-cj-1154495151-head-rgb-s15` | S15→D15 | Hatch | no | no | no | orientation_unobserved | 38.441 | 625.21 | 33.29 | held | orientation_unobserved |
| control | `stock-clearview-cf-1154495151-head-rgb-s15` | S15→D15 | Hatch | yes | no | no | placement_unverified_by_camera | 110.906 | 13.32 | 9.13 | seated | insert |
| candidate | `stock-standsource-cj-2522168299-head-rgb-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 24.899 | 730.49 | 106.61 | free | hold_for_localization |
| control | `stock-clearview-cf-2522168299-head-rgb-s15` | S15→D15 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 142.37 | 35.35 | held | sensor_execution_timeout |
| candidate | `stock-standsource-cj-2525266279-head-rgb-s15` | S15→D15 | Hatch | no | no | no | orientation_not_reached | 42.403 | 609.43 | 61.69 | held | orientation_not_reached |
| control | `stock-clearview-cf-2525266279-head-rgb-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 27.899 | 1952.82 | 95.41 | held | head_localization_lost |
| candidate | `stock-standsource-cj-4144294386-head-rgb-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 37.401 | 1902.24 | 107.96 | held | head_localization_lost |
| control | `stock-clearview-cf-4144294386-head-rgb-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 32.279 | 1383.56 | 168.18 | floor | carry |
