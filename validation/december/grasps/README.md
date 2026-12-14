# Right-hand bench results

No tested command qualifies for transfer. The separate hand fixture can retain the short trim after extraction. The long trim and pillar cover need a new carrying strategy. A short pull can look convincing even while the part rests on the shelf.

### Results reproduced on both hosts

Each cell counts commands or command-condition pairs that passed **both** contact profiles, divided by the number tested per profile. The local V2 and workstation runs matched on every aggregate count, including failure flags.

| Geometry | Short pull | Full extraction | Full extraction under stress |
|---|---:|---:|---:|
| Part 1 | 13/26 | 3/26 | 20/27 |
| Part 2 | 14/26 | 0/100 | 0/18 |
| Part 3, inverse search | 6/6 | 0/6 | 0/18 |
| Synthetic section 1 | 10/26 | 1/35 | 6/9 |
| Synthetic section 2 | 12/26 | 0/100 | 0/18 |
| Synthetic section 3 | No command | No command | No command |

The broad search yielded zero candidates for both third-family meshes. The inverse search recovered short pulls on the measured geometry only. On the synthetic third section, the candidate contacts fell outside the accepted surface or clearance checks. No command passed the complete transfer qualification.

[Local V2 counts](local_v2.json) and [workstation reproduction](workstation_repro.json)

### How to read the reports

Each array lists the number tested per profile, the passes on standard contacts, the passes on fine contacts and the passes common to both. Match the same command and perturbation across profiles. Failure flags can overlap. An all-zero row means the search returned no testable command. These are selected motor commands with shared contact clusters, so the counts cannot estimate independent task reliability.

* **Broad search** samples three families of hand configurations across six meshes. Each mesh receives 252,000 wrist and joint samples. A geometric screen checks opposed contacts. Closure strength variants share geometry.
* **Inverse search** is a second, separate test on the remaining empty family and its synthetic counterpart. A section of the mesh determines the finger spacing. Two section targets, eight optimizer seeds and two digit choices produce 32 closure proposals. These counts exclude internal cost evaluations. Do not add them to the broad search denominator.
* **Short** permits continued shelf support. Only the first 26 ranked geometry commands, or fewer if unavailable, receive this diagnostic.
* **Full** requires a clear rack mouth, no shelf contact in the final hold, opposing fingers and bounded motion of the part relative to the pull. Failures include loss of grip, slip, rack contact, incomplete withdrawal and load violations.
* **Stress** applies nine sensitivity cases to common full-draw passes. When there are none, the first two available commands serve as failure probes. No command is approved for travel, placement or release by this script.

### Provenance

The December 13, 2026 local V2 report used native MuJoCo 4.1.0 on a development Mac. Its broad search reused cached offline geometry samples from the same deterministic seed program. The inverse search was added afterward. The workstation reproduction used native MuJoCo 4.0.1 on the 5090 host and rebuilt the measured and synthetic banks from scratch. The final ranking penalizes angular change more strongly than the initial local ranking. This affects order after screening. Compare aggregate outcomes and code hashes in each file. This experiment uses CPU physics on both machines.

The three synthetic section variants use fixed nonuniform scale factors. Their mass and inertia were recomputed. They test related shape changes, with altered collision approximations. They do not establish performance on unseen factory parts. The inverse search is exploratory and was developed after the broad search. No evidence here certifies a full G1 trajectory or customer metrics.

### Reproduce

Start at the repository root with the frozen input directory in TRIM_ROOT and an empty private working location in OUT. Keep both outside version control. See the [fixture guide](../../../trimstack/grasp_guide.md) for prerequisites, the single-shape command and restrictions.

```sh
umask 077
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m trimstack.grasp_experiment "$TRIM_ROOT" "$OUT/main" --workers 3
python -m trimstack.grasp_pinch "$TRIM_ROOT" part3 "$OUT/pinch"
python -m trimstack.grasp_pinch "$TRIM_ROOT" section-3 "$OUT/pinch" \
  --package "$OUT/main/cad" --spec "$OUT/main/section-3_spec.json"
python -m trimstack.grasp_tests "$OUT/main" "$OUT/pinch"
python validation/december/grasps/aggregate.py repeat "$OUT/main" "$OUT/pinch" > "$OUT/aggregate.json"
```

The aggregator exports selected counts, engine versions and software hashes only. It never includes source geometry, workcell dimensions, poses, machine addresses or user paths.
