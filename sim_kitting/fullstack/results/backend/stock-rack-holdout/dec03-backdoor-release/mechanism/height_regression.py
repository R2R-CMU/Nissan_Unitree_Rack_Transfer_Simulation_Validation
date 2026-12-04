"""Item 22 readout: door height at hand-open regressed on depth and |lateral| with pocket terms, dropping placements
whose door is more than 100 mm from the pocket on any axis (e.g. lane s10-301, door already on the floor).
Inputs: orders-off.json, lanes-off.json from offsets.py. Run from mechanism/."""
import json, numpy as np
R=json.load(open('orders-off.json'))+json.load(open('lanes-off.json'))
ok=[r for r in R if max(abs(v) for v in r['door'])<=100]; print('dropped',len(R)-len(ok))
X=np.array([[r['dest'],*r['door']] for r in ok]); P=np.array([[x[0]==p for p in (1,2,3,4,5)] for x in X],float)
for nm,v in (('depth',X[:,1]),('|lateral|',np.abs(X[:,2]))):
    A=np.c_[P,v]; c=np.linalg.lstsq(A,X[:,3],rcond=None)[0]; r=X[:,3]-A@c
    print(nm,'slope %.2f R2 %.2f'%(c[5],1-r.var()/X[:,3].var()))
