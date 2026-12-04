# Source of the December 1 cohorts

Each cohort's controller and fixture source as a patch against `stock-noparttag-bb`, with a SHA-256 manifest of
every source file in the frozen tree. `stock-wristchain-cx` is under `nov30-wrist-holdout/source/`.

| Cohort | What it adds | Used in |
|---|---|---|
| `stock-rackfit-dj` | 250 mm destination shelf spacing, hatch side aim, still release | `nov30-rack-fit-holdout` |
| `stock-rackcam3-dl` | rack-mounted pocket cameras (profile `head-rack-rgbd`) | development only |
| `stock-carryon3-dx` | give a failed part up and continue the order | `dec01-orders-carry-on`, control of `dec01-orders-upright-torso` |
| `stock-upright4-es`, `stock-upright3-er` | torso upright while walking (two variants) | `dec01-orders-upright-torso` |
| `stock-boundinsert-eu` | 7 s limit on insertion; torso upright while waiting for the signs | `dec01-orders-bounded-insert` |
| `stock-arrive2-ex` | open the hand only when the sensed hand has reached the release point; waist left alone while the hand is in a pocket | development only, not yet in a registered run |
| `stock-rackorders-ev` | orders controller merged with the rack cameras | development only |
| `stock-fitorders-ey` | `stock-arrive2-ex` on the 250 mm destination rack line | development only |
| `stock-rowfam-ez` | one family per destination row (back doors top, hatches middle, pillars bottom) | development only |
