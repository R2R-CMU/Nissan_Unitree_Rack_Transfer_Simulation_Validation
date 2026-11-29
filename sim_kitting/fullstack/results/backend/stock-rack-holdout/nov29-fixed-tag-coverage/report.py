import json
from pathlib import Path
s=Path(__file__).resolve().parent
d=json.loads((s/"result.json").read_text())
a,b=d["splits"]["training"],d["splits"]["holdout"]
text=f"""# How many fixed markers stay in sight?

We decoded the head-camera recordings from two different 15-cell sweeps on the original rack. The first sweep supplied the design data. A solver chose {d['minimum_for_training_visibility']} of the 61 installed fixed tags. This was the smallest set that met the visibility rule on the first sweep: keep two markers visible when two were originally seen, or one marker when only one was seen. The rule does not score frames where the original camera saw none.

| Recorded start set | Head exposures | Originally visible frames still meeting the rule | Frames that lost their last available marker |
|---|---:|---:|---:|
| First 15 starts | {a['exposures']:,} | {a['visible_any_original']-a['below_required']:,}/{a['visible_any_original']:,} | {a['lost_all_visibility']:,} |
| Second 15 starts | {b['exposures']:,} | {b['visible_any_original']-b['below_required']:,}/{b['visible_any_original']:,} | {b['lost_all_visibility']:,} |

The second sweep used the first sweep's selection unchanged. Of the {b['visible_two_original']:,} holdout frames originally seeing at least two fixed markers, {b['visible_two_retained']:,} still saw two. Of the {b['visible_any_original']:,} originally seeing at least one, {b['visible_any_retained']:,} still saw one. These are repeated frames from 15 routes, not independent transfer attempts.

The constraint covers visibility only. It does not check camera pose error, geometric separation between markers, or whether a robot can finish the order when the remaining tags are physically removed. The original simulation recorded all fixed and workpiece tags. The selection applies only to the 61 fixed tags.

[Protocol](protocol.json) · [Selected IDs and per-trial outcomes](result.json) · [Per-exposure detections](frames.csv.gz)
"""
(s/"README.md").write_text(text)
