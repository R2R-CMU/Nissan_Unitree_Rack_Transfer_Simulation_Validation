| Arm | Cohort | Attempted | Seated (95% CI) | Unaided (95% CI) | Drops (95% CI) | Help requests | Seated but help requested | Still held at help request | Unaided cycle, sim s (median, range, n) |
|---|---|---|---|---|---|---|---|---|---|
| control | `stock-clearview-cf` | 60 | 12/60 (0.108, 0.323) | 7/60 (0.048, 0.226) | 18/60 (0.188, 0.432) | 52/60 | 5 | 14 | 35.52 (35.02–39.081, n=7) |
| candidate | `stock-combined2-cq` | 60 | 20/60 (0.217, 0.467) | 13/60 (0.121, 0.342) | 11/60 (0.095, 0.304) | 46/60 | 7 | 13 | 39.02 (33.279–64.451, n=13) |

| Arm | B-pillar | Back door | Hatch | dest bottom | dest middle | dest top |
|---|---|---|---|---|---|---|
| control | 8/20 seated, 7 unaided, 5 drops | 0/20 seated, 0 unaided, 9 drops | 4/20 seated, 0 unaided, 4 drops | 4/20 seated, 4 unaided, 6 drops | 6/20 seated, 3 unaided, 3 drops | 2/20 seated, 0 unaided, 9 drops |
| candidate | 10/20 seated, 7 unaided, 2 drops | 2/20 seated, 1 unaided, 7 drops | 8/20 seated, 5 unaided, 2 drops | 4/20 seated, 4 unaided, 4 drops | 9/20 seated, 9 unaided, 3 drops | 7/20 seated, 0 unaided, 4 drops |

| Arm | Run | Cell | Family | Seated | Unaided | Drop | Stop | Cycle s | Pos err mm | Ang err ° | Final state | Grip lost in |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| candidate | `stock-combined2-cq-416925896-head-rgbd-s01` | S01→D01 | Back door | yes | no | no | placement_unverified_by_camera | 70.388 | 13.61 | 2.9 | seated | open |
| control | `stock-clearview-cf-416925896-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | load_observation_missing | 32.078 | 1901.88 | 89.7 | floor | carry |
| candidate | `stock-combined2-cq-994704857-head-rgbd-s01` | S01→D01 | Back door | no | no | no | placement_unverified_by_camera | 57.069 | 39.08 | 23.98 | target_rack | open |
| control | `stock-clearview-cf-994704857-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | placement_unverified_by_camera | 58.489 | 1328.85 | 108.21 | floor | insert |
| candidate | `stock-combined2-cq-2699199101-head-rgbd-s01` | S01→D01 | Back door | no | no | no | lift_unverified_by_camera | 12.5 | 2643.58 | 111.19 | source_rack | lift |
| control | `stock-clearview-cf-2699199101-head-rgbd-s01` | S01→D01 | Back door | no | no | no | load_observation_missing | 32.138 | 486.11 | 106.1 | held | load_observation_missing |
| candidate | `stock-combined2-cq-3499003728-head-rgbd-s01` | S01→D01 | Back door | no | no | no | no_pinch | 33.639 | 2736.36 | 92.25 | source_rack | None |
| control | `stock-clearview-cf-3499003728-head-rgbd-s01` | S01→D01 | Back door | no | no | yes | load_observation_missing | 44.904 | 1882.47 | 36.53 | floor | carry |
| candidate | `stock-combined2-cq-148859223-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 45.344 | 9.14 | 18.18 | seated | open |
| control | `stock-clearview-cf-148859223-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | placement_unverified_by_camera | 54.307 | 1235.27 | 157.48 | floor | insert |
| candidate | `stock-combined2-cq-1987499570-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 40.502 | 18.02 | 4.64 | seated | open |
| control | `stock-clearview-cf-1987499570-head-rgbd-s02` | S02→D02 | B-pillar | no | no | no | orientation_unobserved | 28.719 | 472.07 | 26.62 | held | orientation_unobserved |
| candidate | `stock-combined2-cq-3722215184-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 45.224 | 12.18 | 3.86 | seated | open |
| control | `stock-clearview-cf-3722215184-head-rgbd-s02` | S02→D02 | B-pillar | yes | no | no | placement_unverified_by_camera | 42.703 | 3.91 | 3.46 | seated | open |
| candidate | `stock-combined2-cq-3906500253-head-rgbd-s02` | S02→D02 | B-pillar | no | no | no | placement_unverified_by_camera | 41.962 | 55.41 | 39.56 | target_rack | open |
| control | `stock-clearview-cf-3906500253-head-rgbd-s02` | S02→D02 | B-pillar | no | no | yes | orientation_unobserved | 30.759 | 1267.75 | 147.39 | floor | orient_payload |
| candidate | `stock-combined2-cq-91802083-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 39.742 | 19.43 | 0.32 | seated | open |
| control | `stock-clearview-cf-91802083-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 40.082 | 30.54 | 2.81 | seated | open |
| candidate | `stock-combined2-cq-1540621595-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 37.841 | 18.92 | 0.73 | seated | open |
| control | `stock-clearview-cf-1540621595-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | placement_unverified_by_camera | 37.901 | 15.9 | 20.23 | target_rack | open |
| candidate | `stock-combined2-cq-2510931118-head-rgbd-s03` | S03→D03 | Hatch | yes | no | no | placement_unverified_by_camera | 40.042 | 15.92 | 1.72 | seated | open |
| control | `stock-clearview-cf-2510931118-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | camera_timeout_load_observation_missing | 26.879 | 456.01 | 122.9 | held | camera_timeout_load_observation_missing |
| candidate | `stock-combined2-cq-3685137029-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | source_observation_missing | 24.279 | 2149.75 | 107.75 | source_rack | None |
| control | `stock-clearview-cf-3685137029-head-rgbd-s03` | S03→D03 | Hatch | no | no | no | source_observation_missing | 22.059 | 2224.39 | 110.15 | source_rack | None |
| candidate | `stock-combined2-cq-631744911-head-rgbd-s04` | S04→D05 | Back door | no | no | no | placement_unverified_by_camera | 39.742 | 467.74 | 136.88 | held | withdraw |
| control | `stock-clearview-cf-631744911-head-rgbd-s04` | S04→D05 | Back door | no | no | no | head_localization_lost | 28.939 | 436.61 | 68.76 | held | head_localization_lost |
| candidate | `stock-combined2-cq-1885968621-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 48.345 | 1225.13 | 28.25 | floor | insert |
| control | `stock-clearview-cf-1885968621-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 75.865 | 1237.99 | 157.48 | floor | insert |
| candidate | `stock-combined2-cq-2312879983-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 59.409 | 1218.5 | 110.02 | floor | insert |
| control | `stock-clearview-cf-2312879983-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 53.107 | 1278.15 | 131.52 | floor | open |
| candidate | `stock-combined2-cq-3034871878-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 57.289 | 1297.66 | 92.86 | floor | insert |
| control | `stock-clearview-cf-3034871878-head-rgbd-s04` | S04→D05 | Back door | no | no | yes | placement_unverified_by_camera | 49.105 | 1225.42 | 176.31 | floor | insert |
| candidate | `stock-combined2-cq-12205869-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | orientation_unobserved | 24.779 | 351.18 | 18.97 | held | orientation_unobserved |
| control | `stock-clearview-cf-12205869-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | placement_unverified_by_camera | 39.662 | 88.31 | 101.69 | target_rack | open |
| candidate | `stock-combined2-cq-219856204-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | placement_unverified_by_camera | 39.662 | 15.2 | 19.54 | target_rack | open |
| control | `stock-clearview-cf-219856204-head-rgbd-s05` | S05→D06 | B-pillar | no | no | yes | placement_unverified_by_camera | 77.544 | 938.76 | 155.27 | floor | lower |
| candidate | `stock-combined2-cq-1832255422-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | released_part_seen_in_requested_pocket | 35.36 | 11.39 | 20.18 | target_rack | open |
| control | `stock-clearview-cf-1832255422-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | orientation_unobserved | 25.019 | 389.71 | 27.89 | held | orientation_unobserved |
| candidate | `stock-combined2-cq-2023698488-head-rgbd-s05` | S05→D06 | B-pillar | no | no | yes | sensor_execution_timeout | 120.001 | 1202.96 | 44.63 | floor | carry |
| control | `stock-clearview-cf-2023698488-head-rgbd-s05` | S05→D06 | B-pillar | no | no | no | orientation_unobserved | 24.359 | 360.73 | 14.66 | held | orientation_unobserved |
| candidate | `stock-combined2-cq-636181277-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_not_reached | 37.381 | 334.43 | 53.45 | held | orientation_not_reached |
| control | `stock-clearview-cf-636181277-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | orientation_unobserved | 36.02 | 380.29 | 33.69 | held | orientation_unobserved |
| candidate | `stock-combined2-cq-1854049547-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 46.584 | 19.46 | 4.6 | seated | open |
| control | `stock-clearview-cf-1854049547-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 44.583 | 35.88 | 32.09 | target_rack | open |
| candidate | `stock-combined2-cq-2888297087-head-rgbd-s06` | S06→D10 | Hatch | yes | yes | no | placed | 39.021 | 19.38 | 0.78 | seated | open |
| control | `stock-clearview-cf-2888297087-head-rgbd-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 47.945 | 27.66 | 4.13 | seated | open |
| candidate | `stock-combined2-cq-3740930776-head-rgbd-s06` | S06→D10 | Hatch | no | no | no | placement_unverified_by_camera | 45.644 | 23.82 | 47.34 | target_rack | open |
| control | `stock-clearview-cf-3740930776-head-rgbd-s06` | S06→D10 | Hatch | yes | no | no | placement_unverified_by_camera | 41.902 | 17.52 | 3.95 | seated | open |
| candidate | `stock-combined2-cq-619239236-head-rgbd-s07` | S07→D07 | Back door | yes | yes | no | placed | 64.451 | 8.03 | 4.28 | seated | open |
| control | `stock-clearview-cf-619239236-head-rgbd-s07` | S07→D07 | Back door | no | no | no | load_observation_missing | 44.083 | 324.64 | 71.53 | held | load_observation_missing |
| candidate | `stock-combined2-cq-1100446880-head-rgbd-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 43.063 | 53.57 | 28.17 | target_rack | open |
| control | `stock-clearview-cf-1100446880-head-rgbd-s07` | S07→D07 | Back door | no | no | no | placement_unverified_by_camera | 42.543 | 55.05 | 26.5 | target_rack | open |
| candidate | `stock-combined2-cq-2921235881-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | placement_unverified_by_camera | 48.805 | 917.34 | 171.67 | floor | open |
| control | `stock-clearview-cf-2921235881-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | placement_unverified_by_camera | 61.03 | 376.39 | 116.66 | target_rack | lower |
| candidate | `stock-combined2-cq-3365345067-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | load_observation_missing | 18.539 | 2264.39 | 178.44 | floor | extract |
| control | `stock-clearview-cf-3365345067-head-rgbd-s07` | S07→D07 | Back door | no | no | yes | load_observation_missing | 18.539 | 2692.6 | 179.32 | floor | extract |
| candidate | `stock-combined2-cq-2699607647-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 39.722 | 18.54 | 2.48 | seated | open |
| control | `stock-clearview-cf-2699607647-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 35.52 | 16.4 | 1.64 | seated | open |
| candidate | `stock-combined2-cq-3132894697-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 41.802 | 17.1 | 3.08 | seated | open |
| control | `stock-clearview-cf-3132894697-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 35.56 | 18.42 | 2.6 | seated | open |
| candidate | `stock-combined2-cq-3495870364-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 34.099 | 18.9 | 4.54 | seated | open |
| control | `stock-clearview-cf-3495870364-head-rgbd-s08` | S08→D08 | B-pillar | no | no | no | placement_unverified_by_camera | 39.241 | 90.53 | 23.42 | target_rack | open |
| candidate | `stock-combined2-cq-3667267544-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 33.279 | 4.61 | 4.32 | seated | open |
| control | `stock-clearview-cf-3667267544-head-rgbd-s08` | S08→D08 | B-pillar | yes | yes | no | placed | 35.52 | 5.17 | 3.21 | seated | open |
| candidate | `stock-combined2-cq-329281643-head-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 35.98 | 4.14 | 6.25 | seated | open |
| control | `stock-clearview-cf-329281643-head-rgbd-s09` | S09→D09 | Hatch | yes | no | no | placement_unverified_by_camera | 38.221 | 11.12 | 0.24 | seated | open |
| candidate | `stock-combined2-cq-449473362-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | placement_unverified_by_camera | 53.647 | 18.04 | 48.79 | target_rack | open |
| control | `stock-clearview-cf-449473362-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | orientation_unobserved | 28.999 | 398.12 | 33.04 | held | orientation_unobserved |
| candidate | `stock-combined2-cq-948010922-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | placement_unverified_by_camera | 37.981 | 12.05 | 26.65 | target_rack | open |
| control | `stock-clearview-cf-948010922-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | placement_unverified_by_camera | 42.863 | 13.96 | 25.77 | target_rack | open |
| candidate | `stock-combined2-cq-3265277152-head-rgbd-s09` | S09→D09 | Hatch | yes | yes | no | placed | 37.981 | 13.1 | 5.75 | seated | open |
| control | `stock-clearview-cf-3265277152-head-rgbd-s09` | S09→D09 | Hatch | no | no | no | load_observation_missing | 22.219 | 372.55 | 126.51 | held | load_observation_missing |
| candidate | `stock-combined2-cq-518082946-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.72 | 1516.64 | 105.22 | source_rack | lift |
| control | `stock-clearview-cf-518082946-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.74 | 1519.86 | 104.3 | held | lift_unverified_by_camera |
| candidate | `stock-combined2-cq-1180039033-head-rgbd-s10` | S10→D13 | Back door | no | no | yes | load_observation_missing | 31.978 | 1561.48 | 95.65 | floor | extract |
| control | `stock-clearview-cf-1180039033-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.4 | 1520.68 | 107.37 | source_rack | lift |
| candidate | `stock-combined2-cq-2190271183-head-rgbd-s10` | S10→D13 | Back door | no | no | no | load_observation_missing | 23.759 | 442.79 | 91.43 | held | load_observation_missing |
| control | `stock-clearview-cf-2190271183-head-rgbd-s10` | S10→D13 | Back door | no | no | no | placement_unverified_by_camera | 36.78 | 52.41 | 32.46 | target_rack | open |
| candidate | `stock-combined2-cq-3624913699-head-rgbd-s10` | S10→D13 | Back door | no | no | no | load_observation_missing | 38.781 | 472.86 | 96.11 | held | load_observation_missing |
| control | `stock-clearview-cf-3624913699-head-rgbd-s10` | S10→D13 | Back door | no | no | no | lift_unverified_by_camera | 12.68 | 1487.66 | 115.69 | source_rack | lift |
| candidate | `stock-combined2-cq-1326881096-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 35.32 | 498.23 | 109.01 | held | load_observation_missing |
| control | `stock-clearview-cf-1326881096-head-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | head_localization_lost | 30.059 | 2432.2 | 168.62 | floor | carry |
| candidate | `stock-combined2-cq-2197619887-head-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | head_localization_lost | 41.562 | 1921.22 | 95.52 | floor | carry |
| control | `stock-clearview-cf-2197619887-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | lift_unverified_by_camera | 12.52 | 2625.54 | 115.98 | source_rack | lift |
| candidate | `stock-combined2-cq-2405690217-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 31.818 | 639.72 | 136.22 | held | load_observation_missing |
| control | `stock-clearview-cf-2405690217-head-rgbd-s11` | S11→D11 | B-pillar | no | no | yes | load_observation_missing | 35.78 | 2171.13 | 90.21 | floor | carry |
| candidate | `stock-combined2-cq-4061504762-head-rgbd-s11` | S11→D11 | B-pillar | yes | yes | no | placed | 47.445 | 4.97 | 1.49 | seated | open |
| control | `stock-clearview-cf-4061504762-head-rgbd-s11` | S11→D11 | B-pillar | no | no | no | load_observation_missing | 31.298 | 493.88 | 143.59 | held | load_observation_missing |
| candidate | `stock-combined2-cq-857185587-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | head_localization_lost | 31.958 | 1368.36 | 129.18 | held | head_localization_lost |
| control | `stock-clearview-cf-857185587-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | placement_unverified_by_camera | 40.782 | 42.16 | 21.13 | target_rack | open |
| candidate | `stock-combined2-cq-2224481557-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 165.6 | 32.96 | held | sensor_execution_timeout |
| control | `stock-clearview-cf-2224481557-head-rgbd-s12` | S12→D12 | Hatch | no | no | yes | released_part_seen_in_requested_pocket | 49.505 | 12.7 | 8.7 | target_rack | open |
| candidate | `stock-combined2-cq-3477448685-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | head_localization_lost | 38.521 | 2841.57 | 136.74 | held | head_localization_lost |
| control | `stock-clearview-cf-3477448685-head-rgbd-s12` | S12→D12 | Hatch | no | no | no | head_localization_lost | 44.624 | 3775.27 | 159.13 | held | head_localization_lost |
| candidate | `stock-combined2-cq-4032740564-head-rgbd-s12` | S12→D12 | Hatch | yes | yes | no | placed | 37.941 | 35.54 | 18.67 | seated | open |
| control | `stock-clearview-cf-4032740564-head-rgbd-s12` | S12→D12 | Hatch | no | no | yes | placement_unverified_by_camera | 47.785 | 116.82 | 40.52 | target_rack | insert |
| candidate | `stock-combined2-cq-1359667519-head-rgbd-s13` | S13→D04 | Back door | no | no | no | placement_unverified_by_camera | 46.444 | 59.72 | 56.9 | target_rack | open |
| control | `stock-clearview-cf-1359667519-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.639 | 2198.96 | 154.29 | source_rack | extract |
| candidate | `stock-combined2-cq-2192753007-head-rgbd-s13` | S13→D04 | Back door | no | no | no | load_observation_missing | 18.639 | 2214.52 | 112.4 | source_rack | extract |
| control | `stock-clearview-cf-2192753007-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.5 | 2232.27 | 103.71 | source_rack | lift |
| candidate | `stock-combined2-cq-2707463539-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | head_localization_lost | 44.043 | 1255.62 | 167.03 | floor | insert |
| control | `stock-clearview-cf-2707463539-head-rgbd-s13` | S13→D04 | Back door | no | no | yes | head_localization_lost | 40.862 | 1324.64 | 163.63 | floor | insert |
| candidate | `stock-combined2-cq-3055519958-head-rgbd-s13` | S13→D04 | Back door | no | no | no | orientation_unobserved | 34.499 | 503.06 | 51.92 | held | orientation_unobserved |
| control | `stock-clearview-cf-3055519958-head-rgbd-s13` | S13→D04 | Back door | no | no | no | lift_unverified_by_camera | 12.5 | 2209.9 | 108.31 | source_rack | lift |
| candidate | `stock-combined2-cq-1548834397-head-rgbd-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 37.941 | 20.7 | 40.42 | target_rack | open |
| control | `stock-clearview-cf-1548834397-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.02 | 6.39 | 1.79 | seated | open |
| candidate | `stock-combined2-cq-2287760194-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.54 | 16.09 | 1.64 | seated | open |
| control | `stock-clearview-cf-2287760194-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 37.14 | 10.08 | 3.83 | seated | open |
| candidate | `stock-combined2-cq-2675126245-head-rgbd-s14` | S14→D14 | B-pillar | no | no | no | placement_unverified_by_camera | 40.222 | 20.94 | 35.09 | target_rack | open |
| control | `stock-clearview-cf-2675126245-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 39.081 | 5.73 | 1.54 | seated | open |
| candidate | `stock-combined2-cq-2865848200-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 41.082 | 6.48 | 2.02 | seated | open |
| control | `stock-clearview-cf-2865848200-head-rgbd-s14` | S14→D14 | B-pillar | yes | yes | no | placed | 35.08 | 14.05 | 1.58 | seated | open |
| candidate | `stock-combined2-cq-123350475-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 35.76 | 2151.26 | 105.11 | held | head_localization_lost |
| control | `stock-clearview-cf-123350475-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | placement_unverified_by_camera | 57.289 | 131.12 | 99.49 | target_rack | open |
| candidate | `stock-combined2-cq-1500707178-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | head_localization_lost | 61.21 | 937.06 | 178.27 | target_rack | carry |
| control | `stock-clearview-cf-1500707178-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | sensor_execution_timeout | 120.001 | 1349.17 | 114.51 | floor | carry |
| candidate | `stock-combined2-cq-1605657073-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | load_observation_missing | 18.619 | 1517.15 | 129.96 | floor | extract |
| control | `stock-clearview-cf-1605657073-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | sensor_execution_timeout | 120.001 | 155.82 | 18.66 | held | sensor_execution_timeout |
| candidate | `stock-combined2-cq-2751432057-head-rgbd-s15` | S15→D15 | Hatch | no | no | no | head_localization_lost | 45.984 | 132.83 | 48.97 | held | head_localization_lost |
| control | `stock-clearview-cf-2751432057-head-rgbd-s15` | S15→D15 | Hatch | no | no | yes | sensor_execution_timeout | 120.001 | 1346.69 | 126.9 | floor | carry |
