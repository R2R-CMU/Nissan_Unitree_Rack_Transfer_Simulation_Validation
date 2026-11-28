# Upper hatch receiving fixture

This test isolates the shape of the receiving pocket. A free rigid hatch settles under gravity between real collision surfaces for 1.5 simulated seconds. Its release position and orientation are varied. There is no robot in these trials. The whole-robot S09 result is recorded separately.

| Physical insert | Upright and supported on design grid | Upright and supported on held-out releases |
|---|---:|---:|
| Original angled web rails | 16/27 | 86/100 |
| Molded nose cradle | 22/27 | 96/100 |
| Lower, wider nose cradle | 27/27 | 96/100 |

The grid covers ±25 mm in depth, ±20 mm across the pocket and ±12° roll. Releases start at rest 12 mm above the seated target. A separate draw of 100 starts adds yaw, horizontal speed, angular speed and release heights between 4 and 25 mm. Every configuration uses the same initial draws. A correct result must have pocket support, less than 50 mm position error, at most 20° orientation error and at most 15° from vertical after settling.

The wider cradle was chosen from 24 families of dimensions tested on the design grid. Both nose cradles succeeded on 96 of the 100 held-out starts. The robot still has to carry the part through the mouth, avoid striking the guides and remove its hand cleanly. The measured full-robot test of the molded nose cradle succeeded for seed 0. [Full robot trace](../../compact-cuda/hatch-nose-v4-seed0-1/verified-poses.json)
