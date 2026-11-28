# Independent trials across all 15 cells

The archive contains 434 single-cell terminal scores across 66 configurations. It contains 23 complete sweeps covering every source cell and all three part families. Each trial started from a freshly stocked rack. The table shows the 11 sweeps that passed the sensor audit and recorded a different robot starting pose for every cell.

| Controller | Seed block | Sensors | Placed without help | Dropped | Needed help | Median time for a successful placement |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| insertion-e | 240613 | Head RGB | 0/15 | 6/15 | 15/15 | — |
| insertion-e | 915047 | Head RGB | 1/15 | 6/15 | 14/15 | 41.18 s |
| insertion-e | 240613 | Head RGB-D | 0/15 | 9/15 | 15/15 | — |
| insertion-e | 915047 | Head RGB-D | 1/15 | 9/15 | 14/15 | 41.46 s |
| insertion-e | 240613 | Head and wrist RGB-D | 2/15 | 8/15 | 13/15 | 38.68 s |
| insertion-e | 915047 | Head and wrist RGB-D | 0/15 | 7/15 | 15/15 | — |
| inspection-d | 240613 | Head RGB | 0/15 | 0/15 | 15/15 | — |
| inspection-d | 240613 | Head RGB-D | 1/15 | 4/15 | 14/15 | 35.88 s |
| inspection-d | 240613 | Head and wrist RGB-D | 1/15 | 6/15 | 14/15 | 37.92 s |
| receiver-l | 240613 | Head RGB | 1/15 | 6/15 | 14/15 | 35.64 s |
| receiver-l | 240613 | Head RGB-D | 2/15 | 9/15 | 13/15 | 37.23 s |

On the same receiver-L starting scenes, head RGB completed S08. Head RGB-D completed S08 and S09. The higher drop count with depth and the small number of successes make a minimum-sensor or speed claim premature. The depth test used only the head camera and onboard proprioception. Five parts from each family were present.

The frozen AJ controller has no prior complete independent sweep. Its separate uninterrupted shipment starts the robot once and stops on the first required intervention. The AJ top rack uses a recessed receiver. Neither the independent runs nor a successful placement from a different fixture count toward that shipment.

The accompanying JSON lists every scored order, seed, robot starting pose and source version for each complete sweep, including the original fixed starts and the original baseline that failed the sensor-isolation audit.
