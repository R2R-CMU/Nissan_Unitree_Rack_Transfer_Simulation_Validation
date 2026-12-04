import json,glob,numpy as np
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
S='/home/r2r/.claude/jobs/8bea872a/tmp/'
MD='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-backdoor-release/mechanism/'
P=json.load(open(MD+'perplace.json')); logs={}
for pat in (S+'stall/stock-posture3-gh-[0-9]*.json',S+'lanes/stock-posture3-gh-bdpilot-*.json'):
    for f in glob.glob(pat): D=json.load(open(f)); logs[D['run']]=D['log']
rows=[];spec=[]; cache={}
for r in P:
    if r['run'] not in cache: t=np.load(R+r['run']+'/trajectory.npz',allow_pickle=True); cache={r['run']:(t['time'],t['qpos'])}
    tm,Q=cache[r['run']]
    E=[e for e in logs[r['run']] if e['order']==r['order']]; lo=[e for e in E if e['phase']=='lower']; op=[e for e in E if e['phase']=='open']
    i0=int(np.argmin(abs(tm-lo[0]['simtime']))); i1=int(np.argmin(abs(tm-op[0]['simtime'])))
    lat=C.local('target',Q[:,:3])[:,1]
    pel=lambda i,h: lat[max(0,i-h):i+h].mean()
    rows.append((r['dh'],r['dp'],(pel(i1,10)-pel(i0,10))*1000,(pel(i1,20)-pel(i0,20))*1000,r['s0']))
    seg=lat[i0-100:i1+100]-np.convolve(lat[i0-100:i1+100],np.ones(41)/41,'same')
    f=np.fft.rfftfreq(len(seg),.02); a=np.abs(np.fft.rfft(seg*np.hanning(len(seg)))); spec.append(f[1+np.argmax(a[1:])])
A=np.array(rows); print('check reproduce dp max diff %.3f'%np.abs(A[:,1]-A[:,2]).max())
print('dominant pelvis lateral freq median %.2f Hz (period %.2f s)'%(np.median(spec),1/np.median(spec)))
print('pelvis lateral change |median| 0.4 s window %.1f, 0.8 s window %.1f mm'%(np.median(abs(A[:,2])),np.median(abs(A[:,3]))))
for c,nm in ((2,'0.4 s'),(3,'0.8 s')):
    X=np.c_[A[:,c],A[:,4],np.ones(len(A))]; co=np.linalg.lstsq(X,A[:,0],rcond=None)[0]; res=A[:,0]-X@co
    print(nm,'corr dh~pelvis %.2f; coef %.3f %.3f; R2 %.2f'%(np.corrcoef(A[:,0],A[:,c])[0,1],co[0],co[1],1-res.var()/A[:,0].var()))
