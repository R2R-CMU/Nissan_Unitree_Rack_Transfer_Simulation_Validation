import json,collections,numpy as np,mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
MD='/home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-backdoor-release/mechanism/'
P=json.load(open(MD+'perplace.json')); r=[x for x in P if x['kind']=='order' and x['acc']][0]; run=r['run']
t=np.load(R+run+'/trajectory.npz',allow_pickle=True); tm=t['time']; Q=t['qpos']; V=t['qvel']; U=t['ctrl']; ap=np.array([str(v) for v in t['active_part']]); oi=t['order_index']; ph=np.array([str(v) for v in t['phase']])
print('keys',list(t.keys()))
m=mujoco.MjModel.from_xml_path(R+run+'/scene.xml'); d=mujoco.MjData(m); f6=np.zeros(6)
part=collections.Counter(ap[oi==r['order']]).most_common(1)[0][0]; pb=m.body(part).id
print('door mass',m.body_subtreemass[pb], 'opt',m.opt.timestep,m.opt.solver,m.opt.iterations)
idx=np.where(oi==r['order'])[0]; i=idx[-1]   # last tick of that order: door released, resting
for i in (idx[-1], idx[-1]+50):
    d.qpos[:]=Q[i]; d.qvel[:]=V[i]; d.ctrl[:]=U[i]; mujoco.mj_forward(m,d); F=np.zeros(3); n1=0
    for k,c in enumerate(d.contact[:d.ncon]):
        b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
        if pb not in (b1,b2): continue
        mujoco.mj_contactForce(m,d,k,f6); fw=c.frame.reshape(3,3).T@f6[:3]
        if b1==pb: fw=-fw; n1+=1
        F+=fw
    print('tick',i,'phase',ph[i],'sum contact force on door (script convention)',F.round(2),'door-as-geom1 contacts',n1,'|qvel door|',np.abs(V[i][m.jnt_dofadr[m.body_jntadr[pb]]:][:6]).max().round(3), 'warn',[w.number for w in d.warning][:4])
