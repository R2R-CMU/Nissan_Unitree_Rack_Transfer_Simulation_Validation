"""Fix error (pelvis position from tags, estimate minus truth, rack frame) against the attitude error the solver was
given (odometry attitude held fixed; truth from trajectory.npz). Scorer-side."""
import json,glob,sys,numpy as np
sys.path.insert(0,'/home/r2r/.local/share/reel-to-real/onboard-frozen-stock-posture3-gh')
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def qmat(q):
    w,x,y,z=q; return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
X=[];Y=[];PH=[];RNG=[]
for f in sorted(glob.glob('stock-*.json')):
    D=json.load(open(f)); t=np.load(R+D['run']+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    for e in D['log']:
        if e['att'] is None or e['phase'] not in ('insert','lower','open','preinsert','orient_payload','verify_placement','withdraw'): continue
        i=int(np.argmin(abs(tm-e['t']))); Rt=qmat(Q[i,3:7]); Ra=np.array(e['att'])
        # tilt error as the rotation taking true up to assumed up, expressed in the rack frame (world-frame small angles)
        ut=Rt[2]; ua=Ra[2]            # world z expressed in body frame (rows)
        up_t=Rt.T@np.array([0,0,1.]); up_a=Ra.T@np.array([0,0,1.])
        # world-frame small-angle tilt error: axis = up_true x up_assumed (both in body frame), rotate to world
        w=Rt@np.cross(up_t,up_a)      # world frame, radians
        wr=C.local('target',np.r_[w])-C.local('target',np.zeros(3))   # rotate into rack frame
        derr=C.local('target',np.r_[e['pos'][:2],0])-C.local('target',np.r_[Q[i,:2],0])
        X.append(np.degrees(wr[:2])); Y.append(derr[:2]*1000); PH.append(e['phase'])
X=np.array(X); Y=np.array(Y)
print('n fixes', len(X))
for k,name in ((0,'depth'),(1,'lateral')):
    A=np.c_[X,np.ones(len(X))]; coef,res,_,_=np.linalg.lstsq(A,Y[:,k],rcond=None)
    pred=A@coef; r2=1-np.var(Y[:,k]-pred)/np.var(Y[:,k])
    print('%s error (sd %.1f mm) ~ %.1f mm/deg x tilt-about-rack-depth + %.1f mm/deg x tilt-about-rack-lateral + %.1f ; R^2 %.2f ; residual sd %.1f mm'%(name,Y[:,k].std(),coef[0],coef[1],coef[2],r2,np.std(Y[:,k]-pred)))
print('tilt error sd (deg) about rack depth axis %.2f, lateral axis %.2f; means %+.2f %+.2f'%(X[:,0].std(),X[:,1].std(),X[:,0].mean(),X[:,1].mean()))
