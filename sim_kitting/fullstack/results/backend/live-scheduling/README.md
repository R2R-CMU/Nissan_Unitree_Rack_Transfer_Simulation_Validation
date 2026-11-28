# Live carry performance on the RTX 5090

The strongest repeatable improvement came from allocating fewer unused GPU solver rows for this fixed 15-part compact workcell. Both configurations stepped at 250 Hz, applied all five torque updates per 20 ms control period and drew the live G1 head and Blender grip views. Both ran the same SONIC and Unitree policy and camera-based docking. The two physics trajectories can diverge because the solver runs in its default parallel contact ordering.

| Loaded-carry test | Default 720 contacts / 1,920 rows | 384 contacts / 1,536 rows |
| --- | ---: | ---: |
| Consecutive trials, real-time factor | 0.330× | 0.450× |
| Interleaved trials, real-time factor | 0.415× | 0.430× |
| Interleaved, p95 time per 20 ms control period | 63.87 ms | 61.22 ms |

The interleaved runs each advanced 25.5 simulated seconds and moved the hatch over 1.62 m using right-hand contact. Each world ran 6,375 physical substeps and processed 164 docking images. Maximum occupancy in both was 306 contacts and 1,236 constraint rows. The same GPU alternated between the two independent worlds every 15 control ticks, in a balanced randomized sequence. The GPU host was shared. Use the interleaved result, a 3.6% carry speedup, when estimating the effect. These timing trials ended after the carry and turning phases. [Interleaved measurements](solver-capacity-interleaved.json)

The default consecutive trial spent 50.86 of its 60.59 ms average carry cycle waiting for the GPU physics frame, including its return to the CPU. Host sensor reconstruction took 0.74 ms per cycle. The docking camera took 6.78 ms on the 41 carry cycles that requested its next image. Each spectator camera ran in a separate process from physics. [Component timings](solver-capacity.json)

The Developer control sends `solver_capacity=compact-15`. The batch CLI accepts `--solver-capacity compact-15` with `--physics-profile sleep-250hz`. Full capacity is the default. The 30-cell worker checks contact counts, constraint counts and the GPU’s latched overflow flags before accepting sensor feedback. An exhausted 48-contact test reservation stopped at 0.040 s with zero accepted transfers. Across 61 prior compact simulations the maximum observed was 308 contacts and 1,240 constraint rows. [Archived peaks](archived-buffer-peaks.json)

Other candidates had smaller or inconsistent effects. Pinning physics to performance cores and rendering to efficiency cores gave 0.583× and 0.498× in two trials. The flanking default runs gave 0.625× and 0.460×. Preclassifying contacts produced identical audit evidence at 366 matched snapshots, but increased the audit cost from 0.10 to 0.20 ms. Combining five substeps into a single capture and using the full-step callback improved overall throughput in one run. Its loaded-carry result was 0.639× versus 0.641×. The two selected head/grip cameras measured faster than adding a third spectator view during pickup approach. [CPU placement](cpu-affinity.json) · [Contact classification](contact-classification.json) · [Control graph](loaded-carry.json) · [Camera count](camera-count.json)

The full S08→D08 B-pillar qualification passed at both capacities. The reduced reservation ran at 0.949× over the full order; default ran at 0.970× on the same fixed rack and seed. Both came to rest on the requested shelf, with no part drop. This CLI qualification included the real docking camera and no spectator views. [Full-order check and replay data](qualification/comparison.json)
