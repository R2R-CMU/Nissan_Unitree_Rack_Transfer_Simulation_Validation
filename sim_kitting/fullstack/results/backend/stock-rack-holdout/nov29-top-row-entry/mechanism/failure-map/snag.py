"""Walk-off orders: was the held part touching the rack while the robot drifted? Kinematic contact check, scorer-side."""
import json,sys,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
cases={'805464039':(266,273),'1925061810':(219,226),'1000131398':(230,238),'2552178964':(176,183)}
for s,(a,b) in cases.items():
    f=R+f'stock-opentop-fi-{s}-head-wrist-rgbd-shipment'
    t=np.load(f+'/trajectory.npz',allow_pickle=True); m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m)
    q=t['qpos']; tm=t['time']; ph=np.array([str(v) for v in t['phase']]); ap=np.array([str(v) for v in t['active_part']])
    pel=m.body('pelvis').id
    def root(b):
        while m.body_parentid[b]>0: b=m.body_parentid[b]
        return b
    i0,i1=np.searchsorted(tm,[a,b]); part=m.body(str(ap[i0])).id
    print('order',s,'part',m.body(part).name)
    for i in range(i0,i1,25):
        d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); mujoco.mj_collision(m,d)
        touch=set(); feet=[]
        for k in d.contact[:d.ncon]:
            ba,bb=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]
            for x,y in ((ba,bb),(bb,ba)):
                if x==part and root(y)!=pel and m.body(y).name!='world' and not m.body(y).name.startswith('part'): touch.add(m.body(root(y)).name)
                if root(x)==pel and 'ankle_roll' in m.body(x).name and m.body(y).name=='world': feet.append(m.body(x).name[0])
        v=(q[min(i+25,len(q)-1),:2]-q[max(i-25,0),:2])/(tm[min(i+25,len(q)-1)]-tm[max(i-25,0)])
        print('  t=%.1f %-14s part touches %-22s feet on floor %-4s pelvis v (%.2f,%.2f) pelvis z %.2f'%(tm[i],ph[i],','.join(sorted(touch)) or '-',''.join(sorted(set(feet))) or '-',*v,q[i,2]))
