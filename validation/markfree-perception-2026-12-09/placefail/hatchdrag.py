"""Hatch placements: part displacement (in the rack-aligned target frame: x into pocket, y sideways, z up) over the
open and withdraw phases, relative to its pose at the end of 'lower', and the hand (grasp site) displacement,
for failed v accepted orders. Recorded state only."""
import json, numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard'
o=[r for r in json.load(open('phases.json')) if r['family']=='upper_hatch_finisher']
for cls in ('accepted','placement_unverified_by_camera'):
    rows=[]
    for r in [x for x in o if x['cls']==cls][:16]:
        run=f"{R}/{r['run']}"; m=mujoco.MjModel.from_xml_path(run+'/scene.xml'); d=mujoco.MjData(m)
        tr=np.load(run+'/trajectory.npz',allow_pickle=True); w=np.where(tr['order_index']==r['k'])[0]; ph=tr['phase']
        ap=tr['active_part'][w[0]]; part=ap if str(ap).startswith('part_') else f'part_{int(ap)+1:02d}'; pb=m.body(part).id; gs=m.site('grasp_center').id
        lo=w[ph[w]=='lower']; op=w[ph[w]=='open']; wd=w[ph[w]=='withdraw']
        if not len(lo) or not len(op) or not len(wd): continue
        def st(i): d.qpos[:]=tr['qpos'][i]; mujoco.mj_kinematics(m,d); return d.xpos[pb].copy(),d.site_xpos[gs].copy()
        p0,h0=st(lo[-1]); yaw=np.arctan2(*(d.xmat[pb].reshape(3,3)[[1,0],0]))
        marks=[('open+0.5',op[len(op)//2]),('open end',op[-1]),('wd 0.4s',wd[min(20,len(wd)-1)]),('wd 0.8s',wd[min(40,len(wd)-1)]),('wd 1.6s',wd[min(80,len(wd)-1)])]
        row=[]
        for name,i in marks:
            p,h=st(i); row.append(np.r_[p-p0,h-h0]*1000)
        rows.append(np.array(row))
    A=np.median(np.array(rows),0)
    print(cls[:9],len(rows),'median world displacement from end of lower (mm): part xyz | hand xyz')
    for (name,_),a in zip(marks,A): print('   %-9s part %s | hand %s'%(name,a[:3].round(0),a[3:].round(0)))
