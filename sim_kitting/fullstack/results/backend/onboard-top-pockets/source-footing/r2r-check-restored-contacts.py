"""Rescore saved restart poses independently, including a recovered result after JSON output failed."""
import json,sys
from hashlib import sha256
from pathlib import Path
import mujoco,numpy as np
from sim_kitting.fullstack.onboard_score import target_point
f=Path(sys.argv[1]);orig=Path(sys.argv[2]);m=mujoco.MjModel.from_xml_path(str(f/'scene.xml'));d=mujoco.MjData(m);body=m.body('part_03').id
dest,R=target_point(m,body,2,'upper_hatch_finisher')
b=np.load(f/'trajectory.npz');archive=np.load(orig/'trajectory.npz')
i0=np.flatnonzero(archive['phase']=='lower')[0]-1
start=float(archive['time'][i0]);hashes={k:sha256(archive[k][i0].tobytes()).hexdigest() for k in ('qpos','qvel','ctrl')}
def measure(i):
    d.qpos[:]=b['qpos'][i];mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
    pair=d.contact.geom[:d.ncon];take=(m.geom_bodyid[pair]==body);yes=take.any(1)&(d.contact.dist[:d.ncon]<=.0005)
    neigh=np.where(take[yes,0],pair[yes,1],pair[yes,0]);g=[m.geom(int(z)).name or m.body(m.geom_bodyid[z]).name for z in neigh];holders=[m.body(m.geom_bodyid[z]).name for z in neigh];off=d.xpos[body]-dest
    return dict(t=round(float(b['time'][i]),3),phase=str(b['phase'][i]),signed_xyz_from_goal_mm=(off*1000).round(2).tolist(),angle_deg=round(float(np.rad2deg(np.arccos(np.clip((np.trace(R.T@d.xmat[body].reshape(3,3))-1)/2,-1,1)))),2),right_hand_digits=sorted({h.split('_')[2] for h in holders if h.startswith('right_hand')}),floor=bool('floor' in g),shelf_contacts=sorted({name for name in g if name.startswith('target_cell03')}))
rows=[measure(i) for i in range(len(b['phase']))]
entries=np.r_[0,np.flatnonzero(b['phase'][:-1]!=b['phase'][1:])+1]
opened=[r for r in rows if r['phase']=='open']; floor=[r for r in rows if r['floor']]
out=dict(restart_file=f.name,recovered_from_saved_free_body_states=True,started_at_s=start,matched_controller_prefix=int(i0)+1,initial_state_sha256=hashes,
         archived_trajectory_sha256=sha256((orig/'trajectory.npz').read_bytes()).hexdigest(),restored_trajectory_sha256=sha256((f/'trajectory.npz').read_bytes()).hexdigest(),raw_states=len(rows),
         first_issued_open=opened[0] if opened else None,first_floor=floor[0] if floor else None,first_state=rows[0],last_state=rows[-1],
         phase_entries=[rows[i] for i in entries])
destfile=Path(sys.argv[3]);destfile.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:out[k] for k in ('started_at_s','first_issued_open','first_floor','last_state')}))
