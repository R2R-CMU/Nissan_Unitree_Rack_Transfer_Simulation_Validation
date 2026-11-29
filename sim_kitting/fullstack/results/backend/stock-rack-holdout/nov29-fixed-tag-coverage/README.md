# How many fixed markers stay in sight?

We decoded the head-camera recordings from two different 15-cell sweeps on the original rack. The first sweep supplied the design data. A solver chose 40 of the 61 installed fixed tags. This was the smallest set that met the visibility rule on the first sweep: keep two markers visible when two were originally seen, or one marker when only one was seen. The rule does not score frames where the original camera saw none.

| Recorded start set | Head exposures | Originally visible frames still meeting the rule | Frames that lost their last available marker |
|---|---:|---:|---:|
| First 15 starts | 4,252 | 3,864/3,864 | 0 |
| Second 15 starts | 3,897 | 3,580/3,631 | 9 |

The second sweep used the first sweep's selection unchanged. Of the 3,378 holdout frames originally seeing at least two fixed markers, 3,335 still saw two. Of the 3,631 originally seeing at least one, 3,622 still saw one. These are repeated frames from 15 routes, not independent transfer attempts.

The constraint covers visibility only. It does not check camera pose error, geometric separation between markers, or whether a robot can finish the order when the remaining tags are physically removed. The original simulation recorded all fixed and workpiece tags. The selection applies only to the 61 fixed tags.

[Protocol](protocol.json) · [Selected IDs and per-trial outcomes](result.json) · [Per-exposure detections](frames.csv.gz)
