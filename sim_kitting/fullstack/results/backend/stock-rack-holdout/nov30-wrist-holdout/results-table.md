| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-doorpinch-cv` | 60 | 28/60 (0.337, 0.6) | 21/60 (0.231, 0.484) | 10/60 (0.083, 0.285) | 39/60 | 7 | 11 | 35.9 (33.719–44.844, n=21) |
| candidate | `stock-wristchain-cx` | 60 | 29/60 (0.352, 0.616) | 28/60 (0.337, 0.6) | 10/60 (0.083, 0.285) | 32/60 | 1 | 10 | 39.4 (33.099–49.766, n=28) |

| Arm | B-pillar | Back door | Hatch | dest bottom | dest middle | dest top |
|---|---|---|---|---|---|---|
| control | 14/20 seated, 12 unaided, 3 drops | 9/20 seated, 7 unaided, 6 drops | 5/20 seated, 2 unaided, 1 drops | 6/20 seated, 6 unaided, 1 drops | 15/20 seated, 14 unaided, 1 drops | 7/20 seated, 1 unaided, 8 drops |
| candidate | 17/20 seated, 17 unaided, 2 drops | 8/20 seated, 8 unaided, 7 drops | 4/20 seated, 3 unaided, 1 drops | 8/20 seated, 8 unaided, 2 drops | 15/20 seated, 15 unaided, 0 drops | 6/20 seated, 5 unaided, 8 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-wristchain-cx-296993071-head-wrist-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 58.089 | 1205.6 | 112.67 | floor | insert |
| control | `stock-doorpinch-cv-296993071-head-rgbd-s01` | S01→D01 | Back door | yes | yes | no | placed | 40.542 | 18.7 | 9.88 | seated | open |
| candidate | `stock-wristchain-cx-1045486396-head-wrist-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 80.043 | 1293.07 | 31.15 | floor | open |
| control | `stock-doorpinch-cv-1045486396-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 42.903 | 15.36 | 2.68 | seated | open |
| candidate | `stock-wristchain-cx-3386144908-head-wrist-rgbd-s01` | S01→D01 | Back door | no | no | yes | sensor_execution_timeout | 120.001 | 1228.26 | 177.52 | floor | insert |
| control | `stock-doorpinch-cv-3386144908-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 45.064 | 89.94 | 106.66 | target_rack | open |
| candidate | `stock-wristchain-cx-3479611695-head-wrist-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 47.145 | 52.65 | 53.74 | target_rack | open |
| control | `stock-doorpinch-cv-3479611695-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | orientation_unobserved | 31.918 | 1221.94 | 149.17 | floor | orient_payload |
| candidate | `stock-wristchain-cx-734766897-head-wrist-rgbd-s02` | S02→D02 | B-pillar | yes | yes | no | placed | 41.022 | 22.06 | 3.27 | seated | open |
| control | `stock-doorpinch-cv-734766897-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 42.062 | 19.17 | 4.57 | seated | open |
| candidate | `stock-wristchain-cx-2039205527-head-wrist-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 51.066 | 1209.76 | 179.94 | floor | insert |
| control | `stock-doorpinch-cv-2039205527-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 42.503 | 17.67 | 2.52 | seated | open |
| candidate | `stock-wristchain-cx-2278964719-head-wrist-rgbd-s02` | S02→D02 | B-pillar | yes | yes | no | placed | 40.862 | 20.3 | 7.58 | seated | open |
| control | `stock-doorpinch-cv-2278964719-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 51.806 | 1386.44 | 148.57 | floor | insert |
| candidate | `stock-wristchain-cx-3806603376-head-wrist-rgbd-s02` | S02→D02 | B-pillar | yes | yes | no | placed | 39.862 | 17.89 | 2.88 | seated | open |
| control | `stock-doorpinch-cv-3806603376-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 62.051 | 1210.81 | 140.42 | floor | insert |
| candidate | `stock-wristchain-cx-1147641558-head-wrist-rgbd-s03` | S03→D03 | Hatch | no | no | no | placement_unverified_by_camera | 41.982 | 47.16 | 31.6 | target_rack | open |
| control | `stock-doorpinch-cv-1147641558-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | load_observation_missing | 26.939 | 475.4 | 132.31 | held | load_observation_missing |
| candidate | `stock-wristchain-cx-2450809806-head-wrist-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.723 | 18.65 | 9.95 | seated | open |
| control | `stock-doorpinch-cv-2450809806-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 43.663 | 9.32 | 2.18 | seated | open |
| candidate | `stock-wristchain-cx-2986176936-head-wrist-rgbd-s03` | S03→D03 | Hatch | no | no | no | source_observation_missing | 21.419 | 2255.72 | 101.64 | source_rack | None |
| control | `stock-doorpinch-cv-2986176936-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | source_observation_missing | 21.019 | 2256.11 | 101.7 | source_rack | None |
| candidate | `stock-wristchain-cx-3573864056-head-wrist-rgbd-s03` | S03→D03 | Hatch | no | no | no | placement_unverified_by_camera | 43.183 | 3.86 | 33.26 | target_rack | open |
| control | `stock-doorpinch-cv-3573864056-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 42.783 | 21.49 | 2.36 | seated | open |
| candidate | `stock-wristchain-cx-1302482656-head-wrist-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 38.121 | 101.07 | 24.07 | target_rack | open |
| control | `stock-doorpinch-cv-1302482656-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 37.821 | 233.27 | 111.54 | held | withdraw |
| candidate | `stock-wristchain-cx-2663099724-head-wrist-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 54.067 | 45.81 | 90.05 | target_rack | open |
| control | `stock-doorpinch-cv-2663099724-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 40.362 | 59.62 | 52.8 | target_rack | open |
| candidate | `stock-wristchain-cx-2815557769-head-wrist-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 50.106 | 1229.35 | 153.59 | floor | insert |
| control | `stock-doorpinch-cv-2815557769-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 43.883 | 57.56 | 28.69 | target_rack | open |
| candidate | `stock-wristchain-cx-3981438862-head-wrist-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 61.85 | 1201.91 | 178.4 | floor | insert |
| control | `stock-doorpinch-cv-3981438862-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | head_localization_lost | 36.56 | 1282.82 | 93.25 | floor | insert |
| candidate | `stock-wristchain-cx-253784359-head-wrist-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 35.28 | 12.67 | 1.89 | seated | open |
| control | `stock-doorpinch-cv-253784359-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.9 | 19.92 | 4.57 | seated | open |
| candidate | `stock-wristchain-cx-722705979-head-wrist-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 33.099 | 7.75 | 3.16 | seated | open |
| control | `stock-doorpinch-cv-722705979-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 33.719 | 11.13 | 1.25 | seated | open |
| candidate | `stock-wristchain-cx-2625902334-head-wrist-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 35.42 | 13.21 | 10.26 | seated | open |
| control | `stock-doorpinch-cv-2625902334-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 35.24 | 18.24 | 2.2 | seated | open |
| candidate | `stock-wristchain-cx-3443377508-head-wrist-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 36.34 | 3.96 | 1.46 | seated | open |
| control | `stock-doorpinch-cv-3443377508-head-rgbd-s05` | S05→D06 | B-pillar | yes | yes | no | placed | 34.459 | 16.65 | 4.34 | seated | open |
| candidate | `stock-wristchain-cx-205504549-head-wrist-rgbd-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 46.344 | 20.19 | 21.59 | target_rack | open |
| control | `stock-doorpinch-cv-205504549-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | camera_timeout_load_observation_missing | 29.259 | 413.64 | 132.33 | held | camera_timeout_load_observation_missing |
| candidate | `stock-wristchain-cx-285464736-head-wrist-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_not_reached | 35.74 | 351.72 | 35.05 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-285464736-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_unobserved | 29.179 | 343.1 | 34.47 | held | orientation_unobserved |
| candidate | `stock-wristchain-cx-1471451889-head-wrist-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_not_reached | 31.138 | 330.58 | 43.69 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-1471451889-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 41.742 | 23.23 | 0.05 | seated | open |
| candidate | `stock-wristchain-cx-4209993310-head-wrist-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_not_reached | 37.421 | 351.79 | 56.77 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-4209993310-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 39.441 | 14.52 | 21.53 | target_rack | open |
| candidate | `stock-wristchain-cx-1992047334-head-wrist-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 39.081 | 4.61 | 3.83 | seated | open |
| control | `stock-doorpinch-cv-1992047334-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 38.921 | 2.22 | 3.03 | seated | open |
| candidate | `stock-wristchain-cx-3028190193-head-wrist-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.222 | 14.19 | 4.96 | seated | open |
| control | `stock-doorpinch-cv-3028190193-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 42.042 | 9.58 | 5.21 | seated | open |
| candidate | `stock-wristchain-cx-3779320845-head-wrist-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.522 | 7.09 | 3.99 | seated | open |
| control | `stock-doorpinch-cv-3779320845-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 40.602 | 10.1 | 2.82 | seated | open |
| candidate | `stock-wristchain-cx-4157835896-head-wrist-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 40.682 | 12.52 | 1.61 | seated | open |
| control | `stock-doorpinch-cv-4157835896-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 35.9 | 11.06 | 2.59 | seated | open |
| candidate | `stock-wristchain-cx-394661262-head-wrist-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 39.521 | 4.05 | 2.88 | seated | open |
| control | `stock-doorpinch-cv-394661262-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 38.661 | 18.57 | 2.39 | seated | open |
| candidate | `stock-wristchain-cx-1419791582-head-wrist-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 39.401 | 16.84 | 2.76 | seated | open |
| control | `stock-doorpinch-cv-1419791582-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 33.879 | 5.39 | 2.11 | seated | open |
| candidate | `stock-wristchain-cx-2635057204-head-wrist-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 39.401 | 15.75 | 2.24 | seated | open |
| control | `stock-doorpinch-cv-2635057204-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 34.559 | 16.99 | 1.4 | seated | open |
| candidate | `stock-wristchain-cx-3167031757-head-wrist-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 34.059 | 5.69 | 3.04 | seated | open |
| control | `stock-doorpinch-cv-3167031757-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 33.839 | 16.6 | 1.3 | seated | open |
| candidate | `stock-wristchain-cx-1036876561-head-wrist-rgbd-s09` | S09→D09 | Hatch | no | no | no | orientation_not_reached | 28.759 | 304.18 | 68.74 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-1036876561-head-rgbd-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 36.3 | 4.29 | 1.08 | seated | open |
| candidate | `stock-wristchain-cx-1166202113-head-wrist-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 34.539 | 7.88 | 3.15 | seated | open |
| control | `stock-doorpinch-cv-1166202113-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | orientation_unobserved | 26.599 | 272.3 | 57.88 | held | orientation_unobserved |
| candidate | `stock-wristchain-cx-1319151664-head-wrist-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 49.766 | 11.16 | 4.94 | seated | open |
| control | `stock-doorpinch-cv-1319151664-head-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 37.881 | 13.79 | 4.76 | seated | open |
| candidate | `stock-wristchain-cx-3954921412-head-wrist-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 33.379 | 10.82 | 4.04 | seated | open |
| control | `stock-doorpinch-cv-3954921412-head-rgbd-s09` | S09→D09 | Hatch | no | no | yes | placement_unverified_by_camera | 37.541 | 935.72 | 31.6 | floor | open |
| candidate | `stock-wristchain-cx-1625159221-head-wrist-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 36.2 | 20.8 | 31.11 | target_rack | open |
| control | `stock-doorpinch-cv-1625159221-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 38.461 | 45.86 | 30.5 | target_rack | open |
| candidate | `stock-wristchain-cx-1718757998-head-wrist-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 36.94 | 56.18 | 32.83 | target_rack | open |
| control | `stock-doorpinch-cv-1718757998-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 37.721 | 77.36 | 69.91 | target_rack | open |
| candidate | `stock-wristchain-cx-2756564431-head-wrist-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 33.739 | 13.5 | 5.68 | seated | open |
| control | `stock-doorpinch-cv-2756564431-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 34.7 | 3.05 | 3.63 | seated | open |
| candidate | `stock-wristchain-cx-3643540784-head-wrist-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 34.74 | 14.24 | 3.95 | seated | open |
| control | `stock-doorpinch-cv-3643540784-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 33.799 | 10.29 | 3.81 | seated | open |
| candidate | `stock-wristchain-cx-2058314930-head-wrist-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 39.481 | 18.17 | 3.43 | seated | open |
| control | `stock-doorpinch-cv-2058314930-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 44.203 | 17.69 | 3.36 | seated | open |
| candidate | `stock-wristchain-cx-2309928360-head-wrist-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 41.082 | 10.14 | 2.05 | seated | open |
| control | `stock-doorpinch-cv-2309928360-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 44.844 | 12.19 | 1.58 | seated | open |
| candidate | `stock-wristchain-cx-2510022742-head-wrist-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | placement_unverified_by_camera | 68.369 | 733.26 | 88.79 | floor | withdraw |
| control | `stock-doorpinch-cv-2510022742-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 40.882 | 11.88 | 9.15 | seated | open |
| candidate | `stock-wristchain-cx-3240612315-head-wrist-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 29.339 | 456.62 | 114.85 | held | load_observation_missing |
| control | `stock-doorpinch-cv-3240612315-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 27.819 | 522.78 | 121.87 | held | load_observation_missing |
| candidate | `stock-wristchain-cx-611674898-head-wrist-rgbd-s12` | S12→D12 | Hatch | no | no | no | placement_unverified_by_camera | 46.084 | 41.15 | 21.89 | target_rack | open |
| control | `stock-doorpinch-cv-611674898-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | load_observation_missing | 29.319 | 492.23 | 124.83 | held | load_observation_missing |
| candidate | `stock-wristchain-cx-1308962673-head-wrist-rgbd-s12` | S12→D12 | Hatch | no | no | no | orientation_not_reached | 32.619 | 517.4 | 48.77 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-1308962673-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | head_localization_lost | 49.105 | 159.7 | 11.56 | held | head_localization_lost |
| candidate | `stock-wristchain-cx-1397868085-head-wrist-rgbd-s12` | S12→D12 | Hatch | no | no | yes | sensor_execution_timeout | 120.001 | 24.8 | 24.31 | target_rack | insert |
| control | `stock-doorpinch-cv-1397868085-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | no_pinch | 28.639 | 2391.27 | 109.63 | source_rack | retry_open |
| candidate | `stock-wristchain-cx-2488609923-head-wrist-rgbd-s12` | S12→D12 | Hatch | no | no | no | orientation_not_reached | 34.9 | 539.02 | 59.82 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-2488609923-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 164.25 | 34.0 | held | sensor_execution_timeout |
| candidate | `stock-wristchain-cx-730849665-head-wrist-rgbd-s13` | S13→D04 | Back door | yes | yes | no | placed | 34.259 | 8.69 | 14.42 | seated | open |
| control | `stock-doorpinch-cv-730849665-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 38.061 | 1232.57 | 125.77 | floor | open |
| candidate | `stock-wristchain-cx-1090143276-head-wrist-rgbd-s13` | S13→D04 | Back door | yes | yes | no | placed | 36.32 | 11.79 | 4.16 | seated | open |
| control | `stock-doorpinch-cv-1090143276-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.539 | 2254.88 | 101.56 | floor | extract |
| candidate | `stock-wristchain-cx-1966907185-head-wrist-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 29.259 | 1314.25 | 26.25 | floor | carry |
| control | `stock-doorpinch-cv-1966907185-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.999 | 2188.87 | 115.96 | source_rack | extract |
| candidate | `stock-wristchain-cx-2288445856-head-wrist-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 50.846 | 658.33 | 92.28 | target_rack | open |
| control | `stock-doorpinch-cv-2288445856-head-rgbd-s13` | S13→D04 | Back door | yes | no | no | placement_unverified_by_camera | 37.481 | 13.84 | 3.08 | seated | open |
| candidate | `stock-wristchain-cx-314603233-head-wrist-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 34.159 | 17.68 | 3.43 | seated | open |
| control | `stock-doorpinch-cv-314603233-head-rgbd-s14` | S14→D14 | B-pillar | no | no | yes | placement_unverified_by_camera | 43.943 | 86.86 | 73.29 | target_rack | open |
| candidate | `stock-wristchain-cx-3157251894-head-wrist-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 41.922 | 17.41 | 1.28 | seated | open |
| control | `stock-doorpinch-cv-3157251894-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.34 | 17.08 | 1.26 | seated | open |
| candidate | `stock-wristchain-cx-3498003900-head-wrist-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 40.942 | 16.77 | 1.25 | seated | open |
| control | `stock-doorpinch-cv-3498003900-head-rgbd-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 38.101 | 31.33 | 35.74 | target_rack | open |
| candidate | `stock-wristchain-cx-3669755775-head-wrist-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 41.802 | 3.14 | 1.77 | seated | open |
| control | `stock-doorpinch-cv-3669755775-head-rgbd-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 44.543 | 86.79 | 72.78 | target_rack | open |
| candidate | `stock-wristchain-cx-9289493-head-wrist-rgbd-s15` | S15→D15 | Hatch | no | no | no | orientation_not_reached | 30.978 | 428.97 | 56.03 | held | orientation_not_reached |
| control | `stock-doorpinch-cv-9289493-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 152.24 | 30.81 | held | sensor_execution_timeout |
| candidate | `stock-wristchain-cx-1174287178-head-wrist-rgbd-s15` | S15→D15 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 146.93 | 67.09 | held | sensor_execution_timeout |
| control | `stock-doorpinch-cv-1174287178-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | placement_unverified_by_camera | 78.104 | 104.36 | 46.81 | target_rack | open |
| candidate | `stock-wristchain-cx-1364212248-head-wrist-rgbd-s15` | S15→D15 | Hatch | no | no | no | placement_unverified_by_camera | 59.63 | 135.7 | 58.05 | target_rack | open |
| control | `stock-doorpinch-cv-1364212248-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 42.803 | 152.26 | 32.41 | held | head_localization_lost |
| candidate | `stock-wristchain-cx-1498281691-head-wrist-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 36.58 | 133.18 | 24.4 | held | head_localization_lost |
| control | `stock-doorpinch-cv-1498281691-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | placement_unverified_by_camera | 64.451 | 132.9 | 50.2 | target_rack | open |
