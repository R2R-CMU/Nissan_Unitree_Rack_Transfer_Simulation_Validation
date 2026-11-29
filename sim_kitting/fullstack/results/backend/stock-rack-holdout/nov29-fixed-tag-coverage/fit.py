"""Solve the training visibility constraints, then evaluate the fixed solution on unseen poses."""
import collections
import csv
import gzip
import json
from pathlib import Path

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp

study=Path(__file__).resolve().parent
with gzip.open(study/"frames.csv.gz","rt") as stream:
    rows=[(r["split"],r["run"],float(r["t"]),frozenset(map(int,r["fixed_ids"].split()))) for r in csv.DictReader(stream)]
patterns=sorted({tuple(sorted(ids)) for split,_,_,ids in rows if split=="training" and ids})
tags=sorted({i for pat in patterns for i in pat})
A=np.array([[i in pat for i in tags] for pat in patterns],dtype=float)
required=np.array([min(len(pat),2) for pat in patterns])
# Sum of all tie-break contributions stays below one additional physical tag.
cost=1 + np.arange(len(tags))/(len(tags)**2+1)
res=milp(cost,integrality=np.ones(len(tags)),bounds=Bounds(0,1),constraints=LinearConstraint(A,required,np.inf),
         options={"mip_rel_gap":0.0})
assert res.success and res.mip_gap==0
keep={k for k,x in zip(tags,res.x) if x>.5}
assert all(len(set(p)&keep)>=min(2,len(p)) for p in patterns)
def summarize(rows):
    counts=collections.Counter()
    for _,_,_,ids in rows:
        n=len(ids);k=len(ids&keep);counts['exposures']+=1
        counts['visible_any_original']+=n>=1;counts['visible_any_retained']+=k>=1
        counts['visible_two_original']+=n>=2;counts['visible_two_retained']+=k>=2
        counts['lost_all_visibility']+=(n>=1 and k==0);counts['below_required']+=(k<min(n,2))
    return dict(counts)
out=dict(installed_fixed=61,training_seen_ids=tags,minimum_for_training_visibility=len(keep),selected_ids=sorted(keep),training_patterns=len(patterns),
         solver_status=res.message,mip_gap=float(res.mip_gap),splits={},trials={})
for split in ("training","holdout"):
    selected=[r for r in rows if r[0]==split]
    out["splits"][split]=summarize(selected)
    for name in sorted({r[1] for r in selected}):out["trials"][name]=summarize(r for r in selected if r[1]==name)
(study/"result.json").write_text(json.dumps(out,indent=2)+"\n")
print(json.dumps({k:out[k] for k in ["minimum_for_training_visibility","selected_ids","splits"]}),flush=True)
