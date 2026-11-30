| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-unitreegait-ct` | 40 | 6/40 (0.057, 0.298) | 5/40 (0.042, 0.268) | 11/40 (0.146, 0.439) | 35/40 | 1 | 7 | 36.3 (35.5–51.346, n=5) |
| candidate | `stock-doorpinch-cv` | 40 | 17/40 (0.27, 0.591) | 13/40 (0.186, 0.491) | 14/40 (0.206, 0.517) | 27/40 | 4 | 3 | 41.24 (33.899–43.443, n=13) |

| Arm | Back door | dest bottom | dest middle | dest top |
|---|---|---|---|---|
| control | 6/40 seated, 5 unaided, 11 drops | 4/8 seated, 4 unaided, 0 drops | 1/8 seated, 1 unaided, 0 drops | 1/24 seated, 0 unaided, 11 drops |
| candidate | 17/40 seated, 13 unaided, 14 drops | 6/8 seated, 6 unaided, 0 drops | 7/8 seated, 7 unaided, 1 drops | 4/24 seated, 0 unaided, 13 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-doorpinch-cv-162157804-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 65.411 | 1262.92 | 163.74 | floor | insert |
| control | `stock-unitreegait-ct-162157804-head-rgbd-s01` | S01→D01 | Back door | no | no | no | camera_timeout_load_observation_missing | 28.119 | 455.39 | 81.89 | held | camera_timeout_load_observation_missing |
| candidate | `stock-doorpinch-cv-708668525-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 47.425 | 117.06 | 32.85 | target_rack | open |
| control | `stock-unitreegait-ct-708668525-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 45.904 | 96.95 | 23.81 | target_rack | open |
| candidate | `stock-doorpinch-cv-871846374-head-rgbd-s01` | S01→D01 | Back door | no | no | no | sensor_execution_timeout | 120.001 | 130.15 | 25.4 | held | sensor_execution_timeout |
| control | `stock-unitreegait-ct-871846374-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 46.084 | 14.17 | 3.49 | seated | open |
| candidate | `stock-doorpinch-cv-1447574430-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 44.423 | 14.89 | 6.27 | seated | open |
| control | `stock-unitreegait-ct-1447574430-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 43.083 | 70.5 | 45.16 | target_rack | open |
| candidate | `stock-doorpinch-cv-1465154887-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 43.763 | 4.38 | 4.0 | seated | open |
| control | `stock-unitreegait-ct-1465154887-head-rgbd-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 31.898 | 2558.47 | 167.91 | source_rack | extract |
| candidate | `stock-doorpinch-cv-1889893201-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 67.29 | 1297.54 | 177.17 | floor | insert |
| control | `stock-unitreegait-ct-1889893201-head-rgbd-s01` | S01→D01 | Back door | no | no | no | no_pinch | 24.019 | 2607.7 | 148.43 | source_rack | None |
| candidate | `stock-doorpinch-cv-2324857164-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 44.403 | 30.2 | 15.15 | seated | open |
| control | `stock-unitreegait-ct-2324857164-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 43.623 | 110.77 | 91.23 | target_rack | open |
| candidate | `stock-doorpinch-cv-3767474682-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 44.563 | 12.98 | 3.91 | seated | open |
| control | `stock-unitreegait-ct-3767474682-head-rgbd-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 28.959 | 457.65 | 90.28 | held | load_observation_missing |
| candidate | `stock-doorpinch-cv-111709786-head-rgbd-s04` | S04→D05 | Back door | no | no | no | head_localization_lost | 37.06 | 74.06 | 44.09 | held | head_localization_lost |
| control | `stock-unitreegait-ct-111709786-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 57.189 | 1217.76 | 117.75 | floor | withdraw |
| candidate | `stock-doorpinch-cv-193184690-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 39.822 | 1256.9 | 91.61 | floor | insert |
| control | `stock-unitreegait-ct-193184690-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 43.283 | 1213.07 | 174.93 | floor | open |
| candidate | `stock-doorpinch-cv-425191488-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 41.042 | 25.1 | 77.67 | target_rack | open |
| control | `stock-unitreegait-ct-425191488-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 50.746 | 1345.01 | 129.3 | floor | insert |
| candidate | `stock-doorpinch-cv-1651319892-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 74.306 | 677.06 | 132.61 | target_rack | insert |
| control | `stock-unitreegait-ct-1651319892-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 38.761 | 71.02 | 31.41 | target_rack | withdraw |
| candidate | `stock-doorpinch-cv-2324653905-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 50.846 | 1252.66 | 172.31 | floor | open |
| control | `stock-unitreegait-ct-2324653905-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 48.685 | 1245.13 | 107.28 | floor | insert |
| candidate | `stock-doorpinch-cv-2894464507-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 65.531 | 1317.33 | 117.76 | floor | insert |
| control | `stock-unitreegait-ct-2894464507-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 46.744 | 639.59 | 169.77 | target_rack | insert |
| candidate | `stock-doorpinch-cv-3924277960-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 42.723 | 79.85 | 28.78 | target_rack | open |
| control | `stock-unitreegait-ct-3924277960-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 115.103 | 1205.26 | 120.69 | floor | insert |
| candidate | `stock-doorpinch-cv-3998133713-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 38.921 | 379.56 | 98.57 | target_rack | open |
| control | `stock-unitreegait-ct-3998133713-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 58.189 | 1277.57 | 115.41 | floor | insert |
| candidate | `stock-doorpinch-cv-398964036-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 42.843 | 8.29 | 4.83 | seated | open |
| control | `stock-unitreegait-ct-398964036-head-rgbd-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 18.599 | 2312.13 | 138.48 | source_rack | extract |
| candidate | `stock-doorpinch-cv-594200592-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 42.663 | 6.45 | 3.17 | seated | open |
| control | `stock-unitreegait-ct-594200592-head-rgbd-s07` | S07→D07 | Back door | no | no | no | lift_unverified_by_camera | 12.4 | 2352.69 | 107.37 | source_rack | lift |
| candidate | `stock-doorpinch-cv-1015121932-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | placement_unverified_by_camera | 45.684 | 1103.24 | 117.38 | floor | open |
| control | `stock-unitreegait-ct-1015121932-head-rgbd-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 43.983 | 31.74 | 21.12 | target_rack | open |
| candidate | `stock-doorpinch-cv-1129233916-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 42.343 | 14.62 | 3.57 | seated | open |
| control | `stock-unitreegait-ct-1129233916-head-rgbd-s07` | S07→D07 | Back door | no | no | no | no_pinch | 26.139 | 2350.52 | 109.96 | held | no_pinch |
| candidate | `stock-doorpinch-cv-1804206274-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.522 | 12.74 | 3.27 | seated | open |
| control | `stock-unitreegait-ct-1804206274-head-rgbd-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 44.644 | 32.39 | 20.97 | target_rack | open |
| candidate | `stock-doorpinch-cv-2140156435-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 42.123 | 14.62 | 4.03 | seated | open |
| control | `stock-unitreegait-ct-2140156435-head-rgbd-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 41.282 | 73.62 | 30.77 | target_rack | open |
| candidate | `stock-doorpinch-cv-2686354940-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 43.443 | 13.71 | 4.02 | seated | open |
| control | `stock-unitreegait-ct-2686354940-head-rgbd-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 31.998 | 2283.57 | 162.65 | source_rack | extract |
| candidate | `stock-doorpinch-cv-3129142305-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 41.242 | 14.43 | 4.98 | seated | open |
| control | `stock-unitreegait-ct-3129142305-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 43.803 | 13.41 | 4.54 | seated | open |
| candidate | `stock-doorpinch-cv-568703594-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 36.3 | 9.14 | 5.23 | seated | open |
| control | `stock-unitreegait-ct-568703594-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 36.3 | 29.09 | 17.06 | seated | open |
| candidate | `stock-doorpinch-cv-916957847-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 37.941 | 85.6 | 119.56 | target_rack | open |
| control | `stock-unitreegait-ct-916957847-head-rgbd-s10` | S10→D13 | Back door | no | no | no | load_observation_missing | 38.101 | 454.24 | 101.91 | held | load_observation_missing |
| candidate | `stock-doorpinch-cv-1250505904-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 35.42 | 10.06 | 4.24 | seated | open |
| control | `stock-unitreegait-ct-1250505904-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.4 | 1509.77 | 108.64 | source_rack | lift |
| candidate | `stock-doorpinch-cv-1645552078-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 33.959 | 10.19 | 5.87 | seated | open |
| control | `stock-unitreegait-ct-1645552078-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 40.082 | 32.15 | 23.07 | target_rack | open |
| candidate | `stock-doorpinch-cv-2500108000-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 33.899 | 9.93 | 4.75 | seated | open |
| control | `stock-unitreegait-ct-2500108000-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 35.5 | 6.73 | 3.82 | seated | open |
| candidate | `stock-doorpinch-cv-2551958116-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 35.46 | 10.09 | 5.59 | seated | open |
| control | `stock-unitreegait-ct-2551958116-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 51.346 | 8.67 | 3.1 | seated | open |
| candidate | `stock-doorpinch-cv-3853993864-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 39.341 | 12.45 | 42.41 | target_rack | open |
| control | `stock-unitreegait-ct-3853993864-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.64 | 1485.37 | 113.68 | source_rack | lift |
| candidate | `stock-doorpinch-cv-4114356879-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 36.22 | 8.98 | 5.09 | seated | open |
| control | `stock-unitreegait-ct-4114356879-head-rgbd-s10` | S10→D13 | Back door | yes | yes | no | placed | 35.52 | 14.46 | 8.89 | seated | open |
| candidate | `stock-doorpinch-cv-705318592-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.639 | 2248.14 | 104.56 | floor | extract |
| control | `stock-unitreegait-ct-705318592-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 58.769 | 1301.61 | 160.9 | floor | open |
| candidate | `stock-doorpinch-cv-774691026-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 38.821 | 1275.09 | 151.02 | floor | open |
| control | `stock-unitreegait-ct-774691026-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 46.684 | 537.71 | 105.66 | target_rack | insert |
| candidate | `stock-doorpinch-cv-945710114-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 19.139 | 2343.12 | 164.23 | floor | extract |
| control | `stock-unitreegait-ct-945710114-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 19.219 | 2003.81 | 136.12 | held | load_observation_missing |
| candidate | `stock-doorpinch-cv-1371275506-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.519 | 2070.82 | 137.63 | held | load_observation_missing |
| control | `stock-unitreegait-ct-1371275506-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.539 | 2252.91 | 109.83 | floor | extract |
| candidate | `stock-doorpinch-cv-1756689151-head-rgbd-s13` | S13→D04 | Back door | no | no | no | placement_unverified_by_camera | 39.702 | 92.13 | 103.67 | target_rack | open |
| control | `stock-unitreegait-ct-1756689151-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 19.199 | 2032.49 | 131.58 | held | load_observation_missing |
| candidate | `stock-doorpinch-cv-2557661367-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 63.991 | 1225.86 | 156.78 | floor | open |
| control | `stock-unitreegait-ct-2557661367-head-rgbd-s13` | S13→D04 | Back door | no | no | no | orientation_unobserved | 27.879 | 515.64 | 65.54 | held | orientation_unobserved |
| candidate | `stock-doorpinch-cv-3651308339-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | placement_unverified_by_camera | 52.527 | 650.25 | 90.32 | target_rack | open |
| control | `stock-unitreegait-ct-3651308339-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 32.138 | 2307.71 | 106.94 | floor | extract |
| candidate | `stock-doorpinch-cv-3959071724-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | load_observation_missing | 18.439 | 2318.69 | 149.66 | floor | extract |
| control | `stock-unitreegait-ct-3959071724-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.3 | 2204.41 | 109.42 | source_rack | lift |
