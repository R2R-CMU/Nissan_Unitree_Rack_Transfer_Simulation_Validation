"""Simulated unloaded SONIC approach using depth, gyro and encoders only.

Controller input is limited to the current sensor packet. No runtime state writes.
The station map supplies the right-hand work position near the outer rack post.
Outputs qualify an approach only. They never enable a grasp or transfer.
"""
import argparse
import json
import multiprocessing as mp
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter
import mujoco as mj
import numpy as np

if __package__:
    from .unloaded import _model, _joint_set, _score, sonic, SonicRackLocomotion
    from .vision import intrinsics
else:
    from unloaded import _model, _joint_set, _score, sonic, SonicRackLocomotion
    from vision import intrinsics


# Policy-side nominal depth-noise spec: the datasheet model sigma(z) = sqrt(floor^2 + (z^2 * disp / (f * baseline))^2)
# with the same functional form as the simulator's stereo model. These are fixed nominal constants. The policy never
# reads the simulator's sensor-error flags or any seed-drawn error, and f comes from the calibrated intrinsics.
# k = 3 is fixed a priori (3-sigma plane band), not tuned. Used only when a caller passes noise_spec (--noise-aware).
NOMINAL_NOISE = dict(floor_m=.0006, disp_px=.08, baseline_m=.07, k=3.)


def nominal_sigma_m(z, f_px, spec):
    z = np.asarray(z, float)
    return np.sqrt(spec['floor_m'] ** 2 + (z ** 2 * spec['disp_px'] / (f_px * spec['baseline_m'])) ** 2)


def plane_band(z, f_px, spec, legacy):
    """Half-width of a plane-fit band. Legacy: the fixed value. Noise-aware: max(legacy, k * sigma_nominal(z)) per point."""
    if spec is None:
        return legacy
    return np.maximum(legacy, spec['k'] * nominal_sigma_m(z, f_px, spec))


# Own-body depth filter (--self-mask, opt-in). Depth points within SELF_MASK_MARGIN_M of the robot's own arm and hand
# geoms (both arms, shoulder pitch link and everything below it) are dropped before the fits. The margin is fixed a priori.
SELF_MASK_MARGIN_M = .04
_ARM_ROOT_BODIES = ('left_shoulder_pitch_link', 'right_shoulder_pitch_link')


def _arm_body_ids(m):
    roots = {m.body(n).id for n in _ARM_ROOT_BODIES}
    ids = []
    for b in range(1, m.nbody):
        x = b
        while x not in roots and x != 0:
            x = m.body_parentid[x]
        if x in roots:
            ids.append(b)
    return np.array(ids, dtype=int)


def own_body_mask(m, d, P, margin=SELF_MASK_MARGIN_M):
    """True for points P (N,3) lying within a bounding sphere of an own-arm geom, grown by margin.

    Sensor-only: uses only the controller's nominal model m, its kinematics d (encoder joints and the controller's own
    attitude estimate, after mj_kinematics) and the points. Each geom is the sphere geom_rbound about its origin, which
    over-covers the true shape, so the filter errs toward dropping points. Vectorized over the points.
    """
    g = np.nonzero(np.isin(m.geom_bodyid, _arm_body_ids(m)))[0]
    out = np.zeros(len(P), bool)
    if len(g) == 0 or len(P) == 0:
        return out
    C = d.geom_xpos[g]
    R = m.geom_rbound[g] + margin
    lo = (C - R[:, None]).min(axis=0)
    hi = (C + R[:, None]).max(axis=0)
    idx = np.nonzero(np.all((P >= lo) & (P <= hi), axis=1))[0]     # cheap box test before the per-sphere loop
    Q = P[idx]
    hit = np.zeros(len(idx), bool)
    for c, r in zip(C, R):
        D = Q - c
        hit |= np.einsum('ij,ij->i', D, D) <= r * r
    out[idx] = hit
    return out


def rack_front(m, d, depth, last_range, heading_bias, noise_spec=None, trace=None, pooled=None, self_mask=False):
    """Find the vertical shelf fronts and the outer edge of the post.

    Camera rays are projected into a level frame using the current encoder pose
    and integrated gyroscope. A narrow line vote allows initial heading error.
    The observed front plane is x=0 in rack coordinates.
    noise_spec=None is the legacy fixed-band path. With a spec, every plane band is max(legacy, k*sigma_nominal(z)),
    and z is each pixel's observed depth. The heading vote is unchanged.
    self_mask=True (opt-in, --self-mask) drops points on the robot's own arm and hand (own_body_mask) before the fits.
    """
    mj.mj_kinematics(m,d)
    mj.mj_camlight(m,d)
    camera = d.cam("g1_head_rgb")
    K = intrinsics(depth.shape)
    if pooled is None:
        v,u = np.nonzero((depth > .15) & (depth < 3.))
        z = depth[v,u]
        P = np.column_stack(((u-K[0,2])*z/K[0,0],(K[1,2]-v)*z/K[1,1],-z))
        P = P @ camera.xmat.reshape(3,3).T + camera.xpos
    else:
        P, z = pooled      # --point-pool (navigation._pooled_fit): points already in this view's frame, with observed depths
    # Relative to pelvis. Remove floor, distant cells and probable self returns.
    ok = (P[:,2]>-.50) & (P[:,2]<.47) & (P[:,1]<.28) & (P[:,1]>-.79)
    ok &= (abs(P[:,0]-last_range)<.23) & (P[:,0]>.18)
    Q = P[ok, :2]
    keep = None
    if self_mask:
        keep = ~own_body_mask(m, d, P[ok])
        Q = Q[keep]
    if trace is not None:   # diagnostic recorder only (NAV_STARTCHECK_LOG); no effect on the fit
        trace.update(n_valid=int(len(z)), n_band=int(ok.sum()), seed_range=float(last_range),
                     cam_fwd_z_deg=float(np.degrees(np.arcsin(np.clip(-camera.xmat.reshape(3, 3)[2, 2], -1., 1.)))))
        if keep is not None:
            trace['n_self_kept'] = int(keep.sum())
    if len(Q) < 180:
        if trace is not None:
            trace['gate'] = 'points'
        return None
    zQ = z[ok] if keep is None else z[ok][keep]
    f_px = K[0,0]
    step = max(1,len(Q)//5000)
    S = Q[::step]
    zS = zQ[::step]
    best = (-1,None,None)
    # The heading vote uses the legacy 3.3 mm bins for both paths: noise-aware bands apply to the plane fits only.
    for a in np.linspace(heading_bias-.105,heading_bias+.105,29):
        x = S[:,0]*np.cos(a)-S[:,1]*np.sin(a)
        votes = np.bincount(np.clip(np.rint(300*x).astype(int),0,750),minlength=751)
        k = int(np.argmax(votes))
        if votes[k]>best[0]:
            best = (votes[k],a,k/300.)
    votes,a,b=best
    if trace is not None:
        trace.update(n_S=int(len(S)), votes=int(votes), vote_a=None if a is None else float(a), vote_b=None if b is None else float(b))
    if votes < 90:
        if trace is not None:
            trace['gate'] = 'vote'
        return None
    for width in (.005,.0025,.002):
        mask = np.abs(S[:,0]*np.cos(a)-S[:,1]*np.sin(a)-b) < plane_band(zS, f_px, noise_spec, width)
        group = S[mask]
        if trace is not None:
            trace.setdefault('groups', []).append(dict(width=width, n=int(len(group)),
                                                       ptp=None if len(group) == 0 else float(np.ptp(group[:,1]))))
        if len(group)<80 or np.ptp(group[:,1])<.11:
            if trace is not None:
                trace['gate'] = 'group_%g' % width
            return None
        slope, inter = np.polyfit(group[:,1],group[:,0],1)
        a=np.arctan(slope)
        b=float(inter*np.cos(a))
    mask = np.abs(Q[:,0]*np.cos(a)-Q[:,1]*np.sin(a)-b) < plane_band(zQ, f_px, noise_spec, .0025)
    edge = Q[mask,0]*np.sin(a)+Q[mask,1]*np.cos(a)
    if trace is not None:
        trace.update(gate='ok', n_edge=int(len(edge)), fit_a=float(a), fit_b=float(b))
    return b,float(a),float(np.percentile(edge,99.9)),len(edge)


def control(pipe,root,weights):
    model=_model(root)
    d=mj.MjData(model)
    d.qpos[:7]=[0.,0.,0.,1.,0.,0.,0.]
    limbs=np.array([model.actuator(n).id for n in sonic.NAMES])
    job=SimpleNamespace(model=model,data=d,targetq=np.zeros(43),kp=np.zeros(43),
                        kd=np.zeros(43),leg_a=limbs[:12])
    job.targetq[limbs]=sonic.HOME
    network=SonicRackLocomotion(job,weights)
    for i in range(12,43):
        n=model.actuator(i).name
        if '_hand_' in n:
            job.kp[i], job.kd[i] = 4.2, .052
        elif 'wrist' in n:
            job.kp[i], job.kd[i] = 140, 3.5
        elif 'waist' in n:
            job.kp[i], job.kd[i] = 420, 13
        else:
            job.kp[i],job.kd[i] = 330, 9
    pipe.send((job.kp,job.kd))
    rack_edge = model.geom('source_post1_0')
    edge_y = rack_edge.pos[1]+rack_edge.size[1]
    approach = next(r for r in json.loads((root/'reach.json').read_text())['slots'] if r['id']=='S13')
    desired_y = approach['qpos_at_target'][1]
    range_m = 1.45
    bias = 0.
    est_y = desired_y
    last_seen = -100
    target_dist = .40
    halt = None
    log=[]
    for tick in range(400):
        packet=pipe.recv()
        if packet is None:
            break
        q,v,gyro,depth = packet
        d.qpos[7:] = q
        d.qvel[6:] = v
        for rate in gyro:
            mj.mju_quatIntegrate(d.qpos[3:7],rate,model.opt.timestep)
        d.qvel[3:6] = gyro[-1] if len(gyro) else 0.
        if depth is not None:
            hit = rack_front(model,d,depth,range_m,bias)
            if hit is not None:
                range_m,bias,edge,n = hit
                est_y = edge_y-edge
                last_seen=tick
                log.append([tick,range_m,bias,est_y,n])
        yaw = sonic.rotation(d.qpos[3:7])
        yaw = np.arctan2(yaw[1,0],yaw[0,0])+bias
        twist=np.zeros(3)
        if tick>=25 and halt is None:
            if tick-last_seen>15:
                halt='rack lost'
            elif range_m < target_dist+.085:
                halt='brake'
            elif tick>=280:
                halt='timeout'
            else:
                vx=min(.32,.15+.45*(range_m-.48))
                vy=np.clip(1.35*(desired_y-est_y),-.135,.135)
                twist=np.array([vx*np.cos(yaw)+vy*np.sin(yaw), vy*np.cos(yaw)-vx*np.sin(yaw),
                                np.clip(-1.2*yaw,-.32,.32)])
        network.command(twist)
        pipe.send((job.targetq,twist,float(yaw),halt))
    pipe.send(dict(observations=log,reason=halt,sonic_calls=network.tracker.calls,
                   planner_calls=network.plans,target_y_m=desired_y,target_distance_m=target_dist,
                   final_range_m=range_m,final_y_m=est_y,last_observation=last_seen))
    pipe.close()


def run(root,weights,out,x,y,yaw,seed):
    out.mkdir(parents=True,exist_ok=False)
    m=mj.MjModel.from_xml_path(str(root/'g1_free.xml'))
    d=mj.MjData(m)
    qa,va,limits = _joint_set(m)
    assert np.isclose(m.opt.timestep,.001)
    d.qpos[[m.joint(n).qposadr[0] for n in sonic.NAMES]]=sonic.HOME
    d.qpos[:3]=[x,y,.765]
    d.qpos[3:7]=[np.cos(yaw/2),0,0,np.sin(yaw/2)]
    mj.mj_forward(m,d)
    parent,child=mp.get_context('spawn').Pipe()
    proc=mp.get_context('spawn').Process(target=control,args=(child,root,weights))
    proc.start()
    child.close()
    kp,kd=parent.recv()
    frames,actions,measurements,depths=[],[],[],[]
    stopped=None
    rng=np.random.default_rng(seed)
    invalid=0
    gyro=np.zeros((20,3))
    with mj.Renderer(m,width=480,height=270,max_geom=8000) as cam:
        cam.enable_depth_rendering()
        tic=perf_counter()
        for tick in range(380):
            depth=None
            if tick % 5 == 0:
                mj.mj_forward(m,d)
                cam.update_scene(d,camera="g1_head_rgb")
                depth=cam.render()
                if seed:
                    depth+=rng.normal(0,.0006,depth.shape)
                    depth[rng.random(depth.shape)<.05]=0.
                depths.append(depth.copy())
            packet = (d.qpos[7:50].copy(),d.qvel[6:49].copy(),gyro.copy() if tick else gyro[:0],depth)
            parent.send(packet)
            target,twist,yaw_est,reason=parent.recv()
            if reason and stopped is None:
                stopped=tick
            measurements.append(np.r_[packet[0],packet[1],gyro.ravel()])
            actions.append(np.r_[twist,yaw_est,target])
            frames.append(d.qpos.copy())
            invalid += int(_score(m,d)[1])
            for j in range(20):
                tau=kp*(target-d.qpos[qa])-kd*d.qvel[va]
                d.ctrl[:]=np.clip(tau,limits[:,0],limits[:,1])
                mj.mj_step(m,d)
                gyro[j]=d.sensor("imu-pelvis-angular-velocity").data
            if stopped is not None and tick>=stopped+75:
                break
        wall=perf_counter()-tic
    parent.send(None)
    result=parent.recv()
    proc.join(timeout=4)
    parent.close()
    if proc.exitcode != 0:
        raise RuntimeError('controller exited unexpectedly')
    frames.append(d.qpos.copy())
    frames=np.array(frames)
    np.savez_compressed(out/'trace.npz',qpos=frames,targets=actions,measurements=measurements,depth=depths)
    Rs=np.array([sonic.rotation(q[3:7]) for q in frames])
    tilt=float(np.degrees(np.arccos(np.clip(Rs[:,2,2],-1.,1.))).max())
    err=[float(d.qpos[0]+result['target_distance_m']),float(d.qpos[1]-result['target_y_m']),
         float(np.arctan2(Rs[-1,1,0],Rs[-1,0,0]))]
    drift=float(np.linalg.norm(frames[-1,:2]-frames[-26,:2]))
    passed=bool(result['reason']=='brake' and invalid==0 and tilt<25 and drift<.04 and
                np.max(np.abs(err[:2]))<.075 and abs(err[2])<.16 and
                d.warning.number.sum()==0 and (len(actions)-result['last_observation'])<12)
    (out/'observations.json').write_text(json.dumps(result.pop('observations')))
    result.update(passed=passed,initial=[x,y,yaw],seed=seed,wall_s=wall,sim_s=float(d.time),
                  rtf=d.time/wall,final_position=d.qpos[:3].tolist(),final_error_xyyaw=err,
                  drift_m=drift,peak_tilt_deg=tilt,unexpected_contacts_at_50hz=invalid,
                  warnings=int(d.warning.number.sum()),trace_sha256=sonic.file_sha256(out/'trace.npz'),
                  code_sha256=sonic.file_sha256(__file__))
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result),flush=True)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--weights',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--pose',nargs=3,type=float,default=[-1.45,1.1425,0.])
    p.add_argument('--seed',type=int,default=0)
    a=p.parse_args()
    run(a.root,a.weights,a.out,*a.pose,a.seed)

