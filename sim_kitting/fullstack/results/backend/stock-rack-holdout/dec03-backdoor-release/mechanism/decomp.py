"""Back doors, hand-open: the controller's error about its own hand, split by counterfactual FK (scorer-side truth):
position = FK(est base position, true attitude) - FK(true); heading = FK(true position, true attitude turned by the
heading error) - FK(true); tilt = FK(true position, estimated attitude with true heading) - FK(true)."""
import json,glob,sys,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def qmul(a,b):
    w1,x1,y1,z1=a; w2,x2,y2,z2=b
    return np.array([w1*w2-x1*x2-y1*y2-z1*z2,w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2])
def yaw(q): w,x,y,z=q; return np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
def zq(a): return np.array([np.cos(a/2),0,0,np.sin(a/2)])
def tilt(q):
    w,x,y,z=q; zax=np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]); return zax
out=[]
for f in sorted(glob.glob('stock-posture3-gh-*.json')):
    D=json.load(open(f)); L=D['log']; run=D['run']; sc=json.load(open(R+run+'/onboard-score.json'))
    t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']
    m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
    def hand(q):
        d.qpos[:]=q; mujoco.mj_kinematics(m,d); return d.site_xpos[sid].copy()
    for n in sorted({e['order'] for e in L}):
        o=sc['by_order'][n]
        if o['family']!='back_door_finisher': continue
        op=[e for e in L if e['order']==n and e['phase']=='open']
        if not op: continue
        e=op[0]; i=int(np.argmin(abs(tm-e['simtime']))); qt=Q[i].copy(); eb=np.array(e['base'])
        Ht=hand(qt)
        q1=qt.copy(); q1[:3]=eb[:3]; Hp=hand(q1)
        dy=np.arctan2(np.sin(yaw(eb[3:7])-yaw(qt[3:7])),np.cos(yaw(eb[3:7])-yaw(qt[3:7])))
        q2=qt.copy(); q2[3:7]=qmul(zq(dy),qt[3:7]); Hy=hand(q2)
        q3=qt.copy(); q3[3:7]=qmul(zq(-dy),eb[3:7]); Ha=hand(q3)
        q4=qt.copy(); q4[:7]=eb; Hall=hand(q4)
        tdeg=np.degrees(np.arccos(np.clip(np.dot(tilt(eb[3:7]),tilt(qt[3:7])),-1,1)))
        out.append(dict(run=run[18:28],dest=o['destination'],acc=bool(o['accepted']),dt=float(abs(tm[i]-e['simtime'])),
            pos=np.linalg.norm(Hp-Ht)*1000,head=np.linalg.norm(Hy-Ht)*1000,tilt=np.linalg.norm(Ha-Ht)*1000,total=np.linalg.norm(Hall-Ht)*1000,
            tilt_deg=tdeg,head_deg=abs(np.degrees(dy)),vec=((Hall-Ht)*1000).round(1).tolist()))
json.dump(out,open('decomp.json','w'))
print('max time misalignment %.3f s'%max(r['dt'] for r in out))
for acc in (True,False):
    L=[r for r in out if r['acc']==acc]
    md=lambda k: np.median([r[k] for r in L]); p9=lambda k: np.percentile([r[k] for r in L],90)
    print('%-6s n=%2d hand error total median %5.1f (p90 %5.1f) | from position %4.1f | heading %4.1f (%.2f deg) | tilt %4.1f (%.2f deg, p90 %.2f)'%('seated' if acc else 'lost',len(L),md('total'),p9('total'),md('pos'),md('head'),md('head_deg'),md('tilt'),md('tilt_deg'),p9('tilt_deg')))
for d in (1,2,3,4,5):
    L=[r for r in out if r['dest']==d]
    print('D%d n=%2d seated %2d  total median %5.1f  tilt part %5.1f  position %4.1f  heading %4.1f'%(d,len(L),sum(r['acc'] for r in L),np.median([r['total'] for r in L]),np.median([r['tilt'] for r in L]),np.median([r['pos'] for r in L]),np.median([r['head'] for r in L])))
