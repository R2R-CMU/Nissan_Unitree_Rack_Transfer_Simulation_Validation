"""Integer covering solver, isolated from the robot runtime."""
import sys,json
import numpy as np
from scipy.optimize import Bounds,LinearConstraint,milp
inputs=json.load(sys.stdin)
ids=inputs["ids"]; unique=inputs["unique"];A=np.asarray([[int(i in pat) for i in ids] for pat in unique]);min_count=np.minimum(2,A.sum(axis=1))
cost=1+np.arange(len(ids))/(len(ids)**2+1)
solve=milp(cost,integrality=np.ones(len(ids)),bounds=Bounds(0,1),constraints=LinearConstraint(A,min_count,np.inf),options={'mip_rel_gap':0.0})
assert solve.success and solve.mip_gap==0
keep=sorted(k for k,val in zip(ids,solve.x) if val>.5);assert all(len(set(keep)&set(pat))>=min(2,len(pat)) for pat in unique)
print(json.dumps({"keep":keep,"gap":float(solve.mip_gap),"message":solve.message}))
