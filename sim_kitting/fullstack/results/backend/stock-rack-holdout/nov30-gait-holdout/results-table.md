| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-combined2-cq` | 60 | 19/60 (0.203, 0.45) | 13/60 (0.121, 0.342) | 14/60 (0.134, 0.36) | 44/60 | 6 | 16 | 38.18 (34.219–44.323, n=13) |
| candidate | `stock-unitreegait-ct` | 60 | 24/60 (0.276, 0.535) | 15/60 (0.147, 0.379) | 14/60 (0.134, 0.36) | 45/60 | 9 | 13 | 34.88 (33.419–45.684, n=15) |

| Arm | B-pillar | Back door | Hatch | dest bottom | dest middle | dest top |
|---|---|---|---|---|---|---|
| control | 8/20 seated, 7 unaided, 4 drops | 2/20 seated, 0 unaided, 5 drops | 9/20 seated, 6 unaided, 5 drops | 5/20 seated, 5 unaided, 5 drops | 9/20 seated, 8 unaided, 2 drops | 5/20 seated, 0 unaided, 7 drops |
| candidate | 13/20 seated, 12 unaided, 4 drops | 3/20 seated, 2 unaided, 8 drops | 8/20 seated, 1 unaided, 2 drops | 8/20 seated, 7 unaided, 2 drops | 11/20 seated, 8 unaided, 3 drops | 5/20 seated, 0 unaided, 9 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-unitreegait-ct-949840557-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 44.463 | 1306.58 | 173.4 | floor | open |
| control | `stock-combined2-cq-949840557-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 71.207 | 1274.38 | 42.72 | floor | insert |
| candidate | `stock-unitreegait-ct-1789138359-head-rgbd-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 28.099 | 460.66 | 89.37 | held | load_observation_missing |
| control | `stock-combined2-cq-1789138359-head-rgbd-s01` | S01→D01 | Back door | no | no | no | sensor_execution_timeout | 120.001 | 123.76 | 33.64 | held | sensor_execution_timeout |
| candidate | `stock-unitreegait-ct-2558528600-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 45.104 | 1377.24 | 111.11 | floor | open |
| control | `stock-combined2-cq-2558528600-head-rgbd-s01` | S01→D01 | Back door | no | no | no | lift_unverified_by_camera | 12.2 | 2672.74 | 106.75 | free | lift |
| candidate | `stock-unitreegait-ct-3855921828-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 43.683 | 1282.73 | 151.33 | floor | open |
| control | `stock-combined2-cq-3855921828-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 53.687 | 2.38 | 5.36 | seated | open |
| candidate | `stock-unitreegait-ct-946318472-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 56.908 | 1277.06 | 173.69 | floor | insert |
| control | `stock-combined2-cq-946318472-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 49.165 | 7.86 | 4.56 | seated | open |
| candidate | `stock-unitreegait-ct-1063947294-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 63.851 | 18.35 | 3.92 | seated | open |
| control | `stock-combined2-cq-1063947294-head-rgbd-s02` | S02→D02 | B-pillar | no | no | no | head_localization_lost | 22.979 | 2151.4 | 126.97 | held | head_localization_lost |
| candidate | `stock-unitreegait-ct-1697769097-head-rgbd-s02` | S02→D02 | B-pillar | no | no | no | placement_unverified_by_camera | 46.024 | 89.75 | 35.26 | target_rack | insert |
| control | `stock-combined2-cq-1697769097-head-rgbd-s02` | S02→D02 | B-pillar | no | no | no | load_observation_missing | 30.099 | 476.07 | 137.15 | held | load_observation_missing |
| candidate | `stock-unitreegait-ct-2220070692-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 48.565 | 292.1 | 53.91 | target_rack | insert |
| control | `stock-combined2-cq-2220070692-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | load_observation_missing | 94.475 | 1568.25 | 177.32 | floor | carry |
| candidate | `stock-unitreegait-ct-1153805214-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.603 | 21.82 | 0.91 | seated | open |
| control | `stock-combined2-cq-1153805214-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 38.121 | 33.8 | 12.0 | seated | open |
| candidate | `stock-unitreegait-ct-1422232500-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 37.241 | 22.57 | 8.44 | seated | open |
| control | `stock-combined2-cq-1422232500-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 37.901 | 31.43 | 1.49 | seated | open |
| candidate | `stock-unitreegait-ct-4198260386-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | load_observation_missing | 27.759 | 467.23 | 135.11 | held | load_observation_missing |
| control | `stock-combined2-cq-4198260386-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 40.322 | 27.87 | 2.84 | seated | open |
| candidate | `stock-unitreegait-ct-4251321800-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 44.283 | 18.72 | 1.22 | seated | open |
| control | `stock-combined2-cq-4251321800-head-rgbd-s03` | S03→D03 | Hatch | no | no | yes | placement_unverified_by_camera | 45.084 | 1233.2 | 121.93 | floor | open |
| candidate | `stock-unitreegait-ct-1089426279-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 51.866 | 1348.0 | 169.39 | floor | insert |
| control | `stock-combined2-cq-1089426279-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 46.784 | 1250.26 | 102.04 | floor | insert |
| candidate | `stock-unitreegait-ct-2627237805-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 47.925 | 1211.61 | 175.77 | floor | insert |
| control | `stock-combined2-cq-2627237805-head-rgbd-s04` | S04→D05 | Back door | no | no | no | load_observation_missing | 28.359 | 498.78 | 89.38 | held | load_observation_missing |
| candidate | `stock-unitreegait-ct-3242071902-head-rgbd-s04` | S04→D05 | Back door | yes | no | no | placement_unverified_by_camera | 37.521 | 36.48 | 15.36 | seated | open |
| control | `stock-combined2-cq-3242071902-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 45.984 | 1277.3 | 178.85 | floor | insert |
| candidate | `stock-unitreegait-ct-4203520885-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 68.249 | 1260.93 | 124.15 | floor | insert |
| control | `stock-combined2-cq-4203520885-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 51.486 | 1245.78 | 99.11 | floor | insert |
| candidate | `stock-unitreegait-ct-1098488209-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.459 | 15.87 | 2.19 | seated | open |
| control | `stock-combined2-cq-1098488209-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.359 | 17.28 | 1.63 | seated | open |
| candidate | `stock-unitreegait-ct-2416799632-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.88 | 17.89 | 4.65 | seated | open |
| control | `stock-combined2-cq-2416799632-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | camera_timeout_load_observation_missing | 32.098 | 376.04 | 100.87 | held | camera_timeout_load_observation_missing |
| candidate | `stock-unitreegait-ct-3061584090-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.559 | 17.01 | 1.29 | seated | open |
| control | `stock-combined2-cq-3061584090-head-rgbd-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 55.768 | 900.59 | 138.65 | floor | open |
| candidate | `stock-unitreegait-ct-3203349932-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 33.699 | 17.12 | 1.5 | seated | open |
| control | `stock-combined2-cq-3203349932-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 38.961 | 13.86 | 4.71 | seated | open |
| candidate | `stock-unitreegait-ct-1157350417-head-rgbd-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 38.741 | 23.88 | 1.59 | seated | open |
| control | `stock-combined2-cq-1157350417-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 40.422 | 16.87 | 0.93 | seated | open |
| candidate | `stock-unitreegait-ct-1620614592-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 43.703 | 11.74 | 4.52 | seated | open |
| control | `stock-combined2-cq-1620614592-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 44.323 | 26.24 | 0.13 | seated | open |
| candidate | `stock-unitreegait-ct-1760733913-head-rgbd-s06` | S06→D10 | Hatch | no | no | yes | placement_unverified_by_camera | 43.243 | 952.54 | 140.51 | floor | withdraw |
| control | `stock-combined2-cq-1760733913-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_not_reached | 42.102 | 354.18 | 56.14 | held | orientation_not_reached |
| candidate | `stock-unitreegait-ct-2973212268-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_unobserved | 29.179 | 321.87 | 35.02 | held | orientation_unobserved |
| control | `stock-combined2-cq-2973212268-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_unobserved | 32.319 | 344.92 | 36.98 | held | orientation_unobserved |
| candidate | `stock-unitreegait-ct-506042988-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.282 | 37.61 | 16.93 | seated | open |
| control | `stock-combined2-cq-506042988-head-rgbd-s07` | S07→D07 | Back door | no | no | no | released_part_seen_in_requested_pocket | 40.322 | 32.41 | 19.67 | target_rack | open |
| candidate | `stock-unitreegait-ct-2895775611-head-rgbd-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 28.219 | 348.61 | 84.23 | held | load_observation_missing |
| control | `stock-combined2-cq-2895775611-head-rgbd-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 28.099 | 336.58 | 87.96 | held | load_observation_missing |
| candidate | `stock-unitreegait-ct-3559420143-head-rgbd-s07` | S07→D07 | Back door | no | no | no | lift_unverified_by_camera | 12.46 | 2355.23 | 107.21 | source_rack | lift |
| control | `stock-combined2-cq-3559420143-head-rgbd-s07` | S07→D07 | Back door | no | no | no | lift_unverified_by_camera | 12.44 | 2340.16 | 110.91 | source_rack | lift |
| candidate | `stock-unitreegait-ct-3613435834-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | placement_unverified_by_camera | 49.205 | 1166.22 | 150.42 | floor | insert |
| control | `stock-combined2-cq-3613435834-head-rgbd-s07` | S07→D07 | Back door | yes | no | no | placement_unverified_by_camera | 39.581 | 38.47 | 16.6 | seated | open |
| candidate | `stock-unitreegait-ct-376532527-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 40.262 | 10.66 | 4.47 | seated | open |
| control | `stock-combined2-cq-376532527-head-rgbd-s08` | S08→D08 | B-pillar | no | no | yes | placement_unverified_by_camera | 38.261 | 77.8 | 35.15 | target_rack | open |
| candidate | `stock-unitreegait-ct-1343900804-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 40.222 | 3.26 | 2.03 | seated | open |
| control | `stock-combined2-cq-1343900804-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 38.181 | 3.59 | 4.83 | seated | open |
| candidate | `stock-unitreegait-ct-1565642012-head-rgbd-s08` | S08→D08 | B-pillar | no | no | yes | placement_unverified_by_camera | 37.721 | 962.14 | 93.41 | floor | open |
| control | `stock-combined2-cq-1565642012-head-rgbd-s08` | S08→D08 | B-pillar | no | no | no | placement_unverified_by_camera | 43.243 | 31.9 | 83.79 | target_rack | open |
| candidate | `stock-unitreegait-ct-4056371646-head-rgbd-s08` | S08→D08 | B-pillar | no | no | no | placement_unverified_by_camera | 43.263 | 68.98 | 47.5 | target_rack | open |
| control | `stock-combined2-cq-4056371646-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 34.619 | 15.61 | 1.5 | seated | open |
| candidate | `stock-unitreegait-ct-293311204-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | orientation_unobserved | 26.619 | 359.84 | 54.64 | held | orientation_unobserved |
| control | `stock-combined2-cq-293311204-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | imu_tilt_limit | 18.139 | 982.08 | 178.68 | held | imu_tilt_limit |
| candidate | `stock-unitreegait-ct-812890500-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | camera_timeout_load_observation_missing | 23.719 | 389.64 | 131.63 | held | camera_timeout_load_observation_missing |
| control | `stock-combined2-cq-812890500-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | camera_timeout_load_observation_missing | 26.139 | 404.82 | 144.11 | held | camera_timeout_load_observation_missing |
| candidate | `stock-unitreegait-ct-2231499847-head-rgbd-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 36.94 | 11.95 | 4.28 | seated | open |
| control | `stock-combined2-cq-2231499847-head-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 35.48 | 2.63 | 2.81 | seated | open |
| candidate | `stock-unitreegait-ct-2947023085-head-rgbd-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 40.742 | 11.24 | 0.66 | seated | open |
| control | `stock-combined2-cq-2947023085-head-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 42.303 | 16.0 | 5.87 | seated | open |
| candidate | `stock-unitreegait-ct-1396433121-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 37.02 | 35.78 | 12.46 | seated | open |
| control | `stock-combined2-cq-1396433121-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 40.122 | 59.94 | 41.59 | target_rack | open |
| candidate | `stock-unitreegait-ct-1454396961-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 40.742 | 57.6 | 10.05 | target_rack | open |
| control | `stock-combined2-cq-1454396961-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 39.942 | 74.12 | 29.5 | target_rack | open |
| candidate | `stock-unitreegait-ct-1509353270-head-rgbd-s10` | S10→D13 | Back door | no | no | no | load_observation_missing | 35.66 | 425.24 | 75.83 | held | load_observation_missing |
| control | `stock-combined2-cq-1509353270-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.66 | 1510.71 | 107.29 | held | lift_unverified_by_camera |
| candidate | `stock-unitreegait-ct-3029642976-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.4 | 1494.59 | 112.56 | source_rack | lift |
| control | `stock-combined2-cq-3029642976-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.4 | 1493.22 | 112.35 | source_rack | lift |
| candidate | `stock-unitreegait-ct-692549636-head-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | placement_unverified_by_camera | 48.965 | 773.84 | 93.8 | floor | withdraw |
| control | `stock-combined2-cq-692549636-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | placement_unverified_by_camera | 50.186 | 14.54 | 27.05 | target_rack | open |
| candidate | `stock-unitreegait-ct-1135430295-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | orientation_unobserved | 36.6 | 518.22 | 59.0 | held | orientation_unobserved |
| control | `stock-combined2-cq-1135430295-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 34.039 | 532.2 | 96.55 | held | load_observation_missing |
| candidate | `stock-unitreegait-ct-2068309523-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 45.564 | 17.49 | 3.21 | seated | open |
| control | `stock-combined2-cq-2068309523-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 33.179 | 595.24 | 129.86 | held | load_observation_missing |
| candidate | `stock-unitreegait-ct-3723780527-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 45.684 | 10.02 | 3.12 | seated | open |
| control | `stock-combined2-cq-3723780527-head-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | load_observation_missing | 36.92 | 1918.67 | 98.55 | floor | carry |
| candidate | `stock-unitreegait-ct-255930537-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | placement_unverified_by_camera | 45.564 | 82.8 | 82.15 | target_rack | open |
| control | `stock-combined2-cq-255930537-head-rgbd-s12` | S12→D12 | Hatch | no | no | yes | released_part_seen_in_requested_pocket | 39.682 | 23.76 | 10.81 | target_rack | open |
| candidate | `stock-unitreegait-ct-327541619-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | camera_timeout_load_observation_missing | 28.259 | 516.68 | 103.45 | held | camera_timeout_load_observation_missing |
| control | `stock-combined2-cq-327541619-head-rgbd-s12` | S12→D12 | Hatch | yes | yes | no | placed | 43.783 | 25.5 | 12.35 | seated | open |
| candidate | `stock-unitreegait-ct-948525806-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | placement_unverified_by_camera | 46.384 | 28.97 | 123.67 | target_rack | open |
| control | `stock-combined2-cq-948525806-head-rgbd-s12` | S12→D12 | Hatch | yes | yes | no | placed | 38.641 | 32.3 | 4.13 | seated | open |
| candidate | `stock-unitreegait-ct-2569699246-head-rgbd-s12` | S12→D12 | Hatch | yes | no | no | sensor_execution_timeout | 120.001 | 12.46 | 14.43 | seated | insert |
| control | `stock-combined2-cq-2569699246-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | lift_unverified_by_camera | 13.08 | 2406.97 | 102.41 | source_rack | lift |
| candidate | `stock-unitreegait-ct-744333922-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.619 | 2182.19 | 119.11 | source_rack | extract |
| control | `stock-combined2-cq-744333922-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.5 | 2226.93 | 100.42 | held | lift_unverified_by_camera |
| candidate | `stock-unitreegait-ct-1463501799-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.68 | 2208.61 | 107.98 | source_rack | lift |
| control | `stock-combined2-cq-1463501799-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.66 | 2204.33 | 109.25 | source_rack | lift |
| candidate | `stock-unitreegait-ct-2358386396-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.519 | 2001.4 | 132.17 | held | load_observation_missing |
| control | `stock-combined2-cq-2358386396-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.499 | 2355.7 | 92.55 | floor | extract |
| candidate | `stock-unitreegait-ct-4221038173-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 44.463 | 1301.64 | 171.99 | floor | open |
| control | `stock-combined2-cq-4221038173-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.739 | 2162.47 | 113.68 | source_rack | extract |
| candidate | `stock-unitreegait-ct-293977486-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 33.419 | 17.67 | 2.32 | seated | open |
| control | `stock-combined2-cq-293977486-head-rgbd-s14` | S14→D14 | B-pillar | no | no | no | head_localization_lost | 32.118 | 1896.89 | 95.27 | held | head_localization_lost |
| candidate | `stock-unitreegait-ct-1433026117-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 33.739 | 9.2 | 2.02 | seated | open |
| control | `stock-combined2-cq-1433026117-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.28 | 18.4 | 2.49 | seated | open |
| candidate | `stock-unitreegait-ct-2071730116-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 34.039 | 4.43 | 1.29 | seated | open |
| control | `stock-combined2-cq-2071730116-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 34.219 | 6.53 | 2.08 | seated | open |
| candidate | `stock-unitreegait-ct-3152995103-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 34.279 | 16.39 | 1.28 | seated | open |
| control | `stock-combined2-cq-3152995103-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.48 | 15.69 | 3.35 | seated | open |
| candidate | `stock-unitreegait-ct-1073062357-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 41.162 | 113.33 | 45.48 | held | head_localization_lost |
| control | `stock-combined2-cq-1073062357-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | load_observation_missing | 37.921 | 997.1 | 121.53 | floor | carry |
| candidate | `stock-unitreegait-ct-1845513538-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | load_observation_missing | 18.659 | 1742.79 | 149.68 | floor | extract |
| control | `stock-combined2-cq-1845513538-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | released_part_seen_in_requested_pocket | 114.304 | 9.17 | 5.7 | target_rack | insert |
| candidate | `stock-unitreegait-ct-3357397462-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 36.84 | 150.59 | 41.09 | held | head_localization_lost |
| control | `stock-combined2-cq-3357397462-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 24.839 | 1155.77 | 89.58 | held | head_localization_lost |
| candidate | `stock-unitreegait-ct-3662944497-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 37.08 | 99.8 | 36.96 | held | head_localization_lost |
| control | `stock-combined2-cq-3662944497-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 25.239 | 773.83 | 140.4 | floor | carry |
