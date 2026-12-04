"""Held pillar's deepest point into the source rack (rack-local x of the part's collision geoms' far corners, minus
the rack mouth x 0.273... measured against the source pocket mouth) at carry start and its maximum over the first 6 s
of carry; pelvis depth and lateral. S11 pilot lanes seeds 411-422, both arms; also pelvis travel toward the rack (max depth gain) in the first 6 s. Scorer-side."""
import json,glob,numpy as np,mujoco,collections
from sim_kitting.fullstack import compact_cell as C
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
MOUTH=.273
out=collections.defaultdict(list); travel=[]
import sys
for f in sorted(glob.glob(R+'stock-%s-s11lane-4[12]*-lane'%sys.argv[1])):
    if not (411<=int(f.split('s11lane-')[1][:3])<=422): continue
    sc=json.load(open(f+'/onboard-score.json'))
    t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; ap=np.array([str(v) for v in t['active_part']])
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    for n in (0,):
        o=sc['by_order'][n]; ca=np.where((oi==n)&(ph=='carry'))[0]
        if not len(ca): continue
        b=m.body(collections.Counter(ap[oi==n]).most_common(1)[0][0]).id
        gs=[g for g in range(m.ngeom) if m.geom_bodyid[g]==b and m.geom_contype[g]]
        def deep(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); best=-9
            for g in gs:
                c=d.geom_xpos[g]; Rg=d.geom_xmat[g].reshape(3,3); h=m.geom_size[g]
                for s in np.array(np.meshgrid([-1,1],[-1,1],[-1,1])).T.reshape(-1,3):
                    p=C.local('source',c+Rg@(s*h)); best=max(best,p[0])
            return best
        dd=[deep(i) for i in ca[:300:10]]; k=int(np.argmax(dd)); i=ca[:300:10][k]
        yaw=lambda j: np.degrees(2*np.arctan2(q[j,6],q[j,3]))
        p0=C.local('source',q[ca[0],:3]); p1=C.local('source',q[i,:3])
        pmax=max(C.local('source',q[j,:3])[0] for j in ca[:300:10])-p0[0]
        travel.append(pmax)
        print(f.split('s11lane-')[1][:3],'ok  ' if o['accepted'] else 'FAIL','deepest %+4.0f mm at %.1f s into carry; pelvis moved depth %+4.0f lateral %+4.0f mm, heading change %+5.1f deg; max pelvis travel toward rack %+4.0f mm'%(1000*(dd[k]-MOUTH),0.2*k,1000*(p1-p0)[0],1000*(p1-p0)[1],yaw(i)-yaw(ca[0]),1000*pmax))
        out[n+1].append((dd[0]-MOUTH,max(dd)-MOUTH,C.local('source',q[ca[0],:3])[0],o['accepted']))
for k in sorted(out):
    a=np.array(out[k],float); print('part %2d n=%2d deepest point past the source mouth (mm, + = inside the rack): carry start median %+.0f, max over first 6 s median %+.0f (range %+.0f..%+.0f) | pelvis depth at carry start %.3f'%(k,len(a),1000*np.median(a[:,0]),1000*np.median(a[:,1]),1000*a[:,1].min(),1000*a[:,1].max(),np.median(a[:,2])))
print('max pelvis travel toward rack in first 6 s: median %+.0f mm, range %+.0f..%+.0f'%(1000*np.median(travel),1000*min(travel),1000*max(travel)))
