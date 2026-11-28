# Three-part engineering order on MuJoCo Warp

The G1 used its right hand to move B-pillar trim from S08 to D08 and upper hatch trim from S09 to D09. The back-door finisher fell at pickup at S07 after one automatic retry. The order stopped after 113.464 simulated seconds. Both delivered parts remained upright through the last pose.

The D09 receiving pocket uses a prototype midspan ledge and a molded nose cradle. A separate test of the same fixture dropped the hatch. These two trials establish the observed outcomes, not a reliability rate for the factory. [Fixture study and both outcomes](../../backend/hatch-side-guide/README.md)

| Requested task | Simulated seconds | Outcome |
|---|---:|---|
| B-pillar | 35.52 | Seated, 3.16 mm from target |
| Upper hatch | 48.04 | Seated, 41.60 mm from target |
| Back-door trim | 25.51 | Dropped at the supplier rack |

Of three attempts, one dropped and one required human help to continue. No person intervened during the recording. No task-specific training episodes were collected. The 250 Hz MuJoCo Warp solver ran on an RTX 5090. SONIC inference used ONNX Runtime on CPU. The minimum factory inference device remains unmeasured. [Nissan KPI measurements](nissan-kpis.json)

[Seven synchronized views](film-views.json) · [Recorded hand and part positions](mixed-proof.jpg) · [Independent final-pose check](verified-poses.json)
