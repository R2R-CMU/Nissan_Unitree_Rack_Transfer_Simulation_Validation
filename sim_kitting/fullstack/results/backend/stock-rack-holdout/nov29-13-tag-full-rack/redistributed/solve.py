"""Select exactly 7 source and 6 destination signs, prioritizing the least covered design order."""
from collections import Counter
import json
import sys
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import csr_matrix

s=json.load(sys.stdin)
ids=s['ids']
by_case={key:Counter(tuple(pat) for _,pat in rows if pat) for key,rows in s['rows'].items()}
patterns=sorted(set().union(*(x.keys() for x in by_case.values())))
assert all(by_case.values())
n=len(ids);m=len(patterns);width=n+2*m+1
one=n+np.arange(m);two=one+m;worst=width-1
rows=[];lo=[];hi=[]


def constrain(indices,values,low,high):
    row=np.zeros(width);row[indices]=values
    rows.append(row);lo.append(low);hi.append(high)


src=[ids.index(i) for i in ids if 100<=i<190 or 300<=i<315]
dst=[i for i in range(n) if i not in src]
assert len(src)==len(dst)==22
constrain(src,1,7,7);constrain(dst,1,6,6)
for j,pattern in enumerate(patterns):
    seen=[ids.index(i) for i in pattern]
    constrain(seen+[one[j]],[-1]*len(seen)+[1],-np.inf,0)
    constrain(seen+[two[j]],[-1]*len(seen)+[2],-np.inf,0)
avg=np.zeros(m)
for counts in by_case.values():
    norm=np.array([counts[p]/counts.total() for p in patterns])
    avg+=norm/len(by_case)
    constrain([*one,worst],[*-norm,1],-np.inf,0)

def solve(c):
    answer=milp(c,integrality=np.r_[np.ones(n+2*m),0],bounds=Bounds(0,1),
                constraints=LinearConstraint(csr_matrix(np.stack(rows)),lo,hi),options={'mip_rel_gap':0})
    if not answer.success:raise ValueError(answer.message)
    return answer

cost=np.zeros(width);cost[worst]=-1
first=solve(cost);floor=float(first.x[worst])
constrain([worst],[1],floor-1e-8,1)
gain=np.zeros(width);gain[one]=avg;gain[two]=avg
second=solve(-gain)
constrain(list(np.flatnonzero(gain)),gain[gain!=0],-second.fun-1e-8,np.inf)
# Resolve ties lexicographically in small integer blocks to avoid large coefficients.
for start in range(0,n,10):
    block=list(range(start,min(start+10,n)))
    priority=2**np.arange(len(block)-1,-1,-1)
    cost=np.zeros(width);cost[block]=-priority
    final=solve(cost)
    value=round(-final.fun)
    constrain(block,priority,value,value)
keep=[v for v,x in zip(ids,final.x) if x>.5]
assert len(keep)==13 and sum(ids.index(i) in src for i in keep)==7
print(json.dumps(dict(kept_ids=keep,worst_design_fraction=floor,mean_one_plus_two_at_optimum=float(-second.fun),
                      design_orders=len(by_case),distinct_nonempty_patterns=m)))
