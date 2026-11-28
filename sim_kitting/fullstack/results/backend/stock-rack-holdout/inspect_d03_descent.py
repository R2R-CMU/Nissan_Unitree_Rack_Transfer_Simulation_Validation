"""Static swept-volume test using recorded pre-opening state. No dynamics or control calls."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from sim_kitting.fullstack.compact_cell import local
from sim_kitting.fullstack.onboard_score import target_point


def quaternion(matrix):
    out=np.empty(4);mj.mju_mat2Quat(out,np.asarray(matrix).flatten());return out


def rotation_vector(matrix):
    quat=quaternion(matrix)
    if quat[0]<0:quat=-quat
    length=np.linalg.norm(quat[1:])
    return quat[1:]*2*np.arctan2(length,quat[0])/length if length>1e-12 else np.zeros(3)


def rotation_matrix(vector):
    angle=np.linalg.norm(vector)
    if angle<1e-12:return np.eye(3)
    quat=np.empty(4);mj.mju_axisAngle2Quat(quat,vector/angle,float(angle))
    matrix=np.empty(9);mj.mju_quat2Mat(matrix,quat);return matrix.reshape(3,3)


def study(folder):
    model=mj.MjModel.from_xml_path(str(folder/'scene.xml'))
    data=mj.MjData(model)
    trajectory=np.load(folder/'trajectory.npz')
    i=int(np.flatnonzero(trajectory['phase']=='open')[0])-1
    original=trajectory['qpos'][i].copy()
    arm=[j for j in range(model.njnt) if model.joint(j).name.startswith(('right_shoulder_', 'right_elbow_', 'right_wrist_'))]
    jpos=model.jnt_qposadr[arm]
    jvel=model.jnt_dofadr[arm]
    limits=model.jnt_range[arm]
    part=model.body('part_03').id
    wrist=model.body('right_wrist_yaw_link').id
    root=model.body('pelvis').id
    addr=model.joint('part_03_free').qposadr.item()
    goal, goal_R=target_point(model,part,2,'upper_hatch_finisher')
    data.qpos[:]=original
    def fk():
        mj.mj_kinematics(model,data);mj.mj_comPos(model,data)
    fk()
    start=data.xpos[part].copy()
    start_R=data.xmat[part].reshape(3,3).copy()
    wpos=data.xpos[wrist].copy()
    wrot=data.xmat[wrist].reshape(3,3).copy()
    name=[model.geom(g).name for g in range(model.ngeom)]
    body=model.geom_bodyid
    delta=goal-start
    turn=rotation_vector(goal_R@start_R.T)

    def contacts():
        mj.mj_collision(model,data)
        overlaps=[]
        for c in data.contact[:data.ncon]:
            for a,b in (c.geom,c.geom[::-1]):
                if not name[b].startswith('target_') or c.dist>=0:
                    continue
                if body[a]==part or model.body_rootid[body[a]]==root:
                    overlaps.append((name[a] or model.body(body[a]).name,name[b],round(-float(c.dist)*1000,2)))
        return overlaps

    def probe(position,rotation):
        # The recorded hand-to-part transform is preserved for each pose probe.
        target=position+rotation@(wpos-start);R=rotation@wrot
        for _ in range(22):
            fk()
            e=target-data.xpos[wrist]
            a=rotation_vector(R@data.xmat[wrist].reshape(3,3).T)
            if np.linalg.norm(e)<.00008 and np.linalg.norm(a)<.0005:break
            Jp=np.zeros((3,model.nv));Jr=Jp.copy()
            mj.mj_jacBody(model,data,Jp,Jr,wrist)
            J=np.vstack((Jp[:,jvel],.35*Jr[:,jvel]))
            dq=J.T@np.linalg.solve(J@J.T+2e-5*np.eye(6),np.r_[e,.35*a])
            data.qpos[jpos]=np.clip(data.qpos[jpos]+np.clip(dq,-.08,.08),limits[:,0],limits[:,1])
        fk()
        error=float(np.linalg.norm(data.xpos[wrist]-target)*1000)
        angular=float(np.linalg.norm(rotation_vector(R@data.xmat[wrist].reshape(3,3).T))*180/np.pi)
        achieved=data.xmat[wrist].reshape(3,3)@wrot.T
        data.qpos[addr:addr+3]=data.xpos[wrist]+achieved@(start-wpos)
        quat=quaternion(achieved@start_R)
        data.qpos[addr+3:addr+7]=quat;fk()
        return error,angular,contacts()

    paths={}
    for method in ['down','center_then_down','align_then_down']:
        data.qpos[:]=original;fk()
        planar=np.r_[delta[:2],0.] if method!='down' else np.zeros(3)
        angular=turn if method=='align_then_down' else np.zeros(3)
        rows=[]
        for stage in ('adjust','lower'):
            if stage=='adjust' and method=='down':continue
            n=max(2,int(np.ceil(max(np.linalg.norm(planar),.14*np.linalg.norm(angular))/.001))) if stage=='adjust' else max(2,int(np.ceil(abs(delta[2])/.001)))
            for step in range(1,n+1):
                fraction=step/n
                xyz=start+planar*(fraction if stage=='adjust' else 1.)
                if stage=='lower':xyz[2]+=delta[2]*fraction
                R=rotation_matrix(angular*(fraction if stage=='adjust' else 1.))
                err,ang,overlap=probe(xyz,R)
                rows.append(dict(stage=stage,fraction=round(fraction,3),drop_mm=round(float((start[2]-xyz[2])*1000),2),
                                 wrist_error_mm=round(err,3),wrist_error_deg=round(ang,3),overlap=overlap))
        def first(subject,threshold):
            for row in rows:
                match=[s for s in row['overlap'] if (s[0].startswith('part_03'))==(subject=='part') and s[2]>=threshold]
                if match:return {k:v for k,v in row.items() if k!='overlap'}|{'pairs':match[:6]}
        paths[method]=dict(first_half_mm_workpiece=first('part',.5),first_half_mm_robot=first('robot',.5),
                          first_2mm_robot=first('robot',2),at_requested_height=rows[-1],
                          largest_wrist_error_mm=max(x['wrist_error_mm'] for x in rows),
                          largest_wrist_error_deg=max(x['wrist_error_deg'] for x in rows))
    data.qpos[:]=original;fk()
    current=contacts()
    source=json.loads((folder/'onboard-score.json').read_text())
    ev=source['provenance']['vision']['events']
    return dict(run=folder.name,recorded_time=float(trajectory['time'][i]),original_open_time=float(trajectory['time'][i+1]),
                initial_distance_inward_lateral_height_mm=((local('target',start)-local('target',goal))*1000).round(2).tolist(),
                initial_angle_error_deg=round(float(np.rad2deg(np.linalg.norm(turn))),2),initial_contacts=current,paths=paths,
                actual_terminal=source['by_order'][0],last_orientation_event=next((e for e in reversed(ev) if e.get('event')=='measured_placement_orientation'),None))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path);p.add_argument('runs',nargs='+',type=Path);args=p.parse_args()
    result=dict(scope='Offline 1 mm kinematic probes of archived closed-hand poses with fixed torso, finger angles and held-part transform. Kinematic feasibility excludes collisions. Contacts are reconstructed distances between the actual physical geoms. No dynamics, online sensing or motor tests.',runs=[study(f) for f in args.runs])
    args.output.write_text(json.dumps(result,indent=2)+'\n')
