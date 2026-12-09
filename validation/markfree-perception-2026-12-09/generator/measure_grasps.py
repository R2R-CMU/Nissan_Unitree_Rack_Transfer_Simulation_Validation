"""Measure the grasp each recorded order actually made: at the last close-phase frame, the grasp_center site and the
wrist in the part body frame, for all parts of the recorded run. Read-only replay. Output: JSON in this folder."""
import json, numpy as np, mujoco
RUN='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-1373938591-head-wrist-rgbd-shipment'
FAMILY={**{k:'back_door' for k in (1,4,7,10,13)},**{k:'pillar' for k in (2,5,8,11,14)},**{k:'hatch' for k in (3,6,9,12,15)}}
t=np.load(RUN+'/trajectory.npz', allow_pickle=True)
ph=t['phase']; ap=t['active_part']
m=mujoco.MjModel.from_xml_path(RUN+'/scene.xml'); d=mujoco.MjData(m)
site=m.site('grasp_center').id; wb=m.body('right_wrist_yaw_link').id
out={}
for part in sorted({p for p in ap.tolist() if p.startswith('part_')}):
    idx=np.where((ph=='close')&(ap==part))[0]
    if len(idx)==0: continue
    i=idx[-1]; d.qpos[:]=t['qpos'][i]; mujoco.mj_forward(m,d)
    pb=m.body(part).id; Rp=d.xmat[pb].reshape(3,3); pp=d.xpos[pb]
    off=Rp.T@(d.site_xpos[site]-pp); Rw=Rp.T@d.xmat[wb].reshape(3,3)
    # Euler z of part (yaw) for the record
    out[part]=dict(time=float(t['time'][i]),off_mm=(off*1000).round(2).tolist(),wrist=Rw.round(4).tolist())
    print(part, FAMILY.get(int(part[-2:])), 'site_off_mm', (off*1000).round(1), 'wrist_R_diag', np.round(np.diag(Rw),3))
json.dump(out,open('/home/r2r/.local/share/r2r-grasp-lib/generator/measured_grasps.json','w'),indent=1)
