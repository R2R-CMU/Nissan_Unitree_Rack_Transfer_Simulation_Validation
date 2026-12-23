"""This process never receives a plant model, base or part poses, contacts, or evaluator data."""
from dataclasses import dataclass
from pathlib import Path
import os
import numpy as np
import mujoco as mj
from .job import read,sha
from .motion import Pick,observe_qpos as dock_qpos,INDEX_CLEAR_M,_matrix
from .vision import make_spec,estimate,mask_points,intrinsics,_inputs,_cad,_design
from .grasps import rank
from .sensor_contract import validate
from .inhand import estimate_in_hand,refused
from .inhand_filter import WindowFilter
from . import gyro_bias as _gyro_bias
from .motion import _model as _motion_model
# S0-GB: TRIM_GYRO_BIAS=legchain turns on the leg-chain gyro bias; unset is off; any other value stops the import (fail fast).
_GLB_MODE=_gyro_bias.mode_from_env(os.environ.get('TRIM_GYRO_BIAS'))

def cad_path(root,slot):
    slots,parts=_design(str(Path(root).resolve()))
    return str(Path(root)/parts[slots[slot]['part']]['visual'])

# Amendment 8 re-look. Off unless TRIM_RELOOK=1. Triggered only by the half-surface refusal, before any pick.
# Each look is an executed waist move (50-vector indices: 19 waist yaw, 21 waist pitch), then a settle test.
RELOOK=os.environ.get('TRIM_RELOOK','0')=='1'

def settings_for(config):
    # Explicit per-trial settings. Keys absent from the config fall back to the dev env knobs,
    # so older recorded runs replay under the same conditions as before.
    relook=bool(config.get('relook',RELOOK))
    relook_max=int(config.get('relook_max',RELOOK_MAX)) if relook else 0
    if not 0<=relook_max<=len(RELOOK_MOVES):raise ValueError('relook_max must be 0 to %d'%len(RELOOK_MOVES))
    lr=config.get('left_rest')   # recorded in the run config; a config without the key (older runs) means OFF
    from .left_rest import checked_roll
    return dict(relook=relook,relook_max=relook_max,index_clear=float(config.get('index_clear',INDEX_CLEAR_M)),
                left_rest=None if lr is None else checked_roll(lr))
HOLD_REASON_TRANSFER='visual lift confirmation required'   # Pick's end-of-hold reason (motion.Pick._finish)
REFUSAL_REASON='observability refused: half-surface fits disagree'
RELOOK_MAX=2
RELOOK_MOVES=(((19,3.),),((21,-4.),))   # look 1: yaw +3 deg; look 2: pitch -4 deg (pre-declared)
RELOOK_DURATION=.5        # s, smooth move
RELOOK_TIMEOUT=1.5        # s after the move; a timeout is a terminal refusal
RELOOK_TOL=.02            # rad, max joint error at settle
RELOOK_RATE=.05           # rad/s, max joint speed at settle
RELOOK_HOLD=.1            # s the settle test must hold

class WaistLook:
    """Smooth waist move through the motor PD law, then a settle test. Inputs are encoders and the pelvis IMU only."""
    def __init__(self,arm,q_now,moves):
        self.arm=arm; self.t=0.; self.held=0.; self.fail=None; self.state='moving'
        q_to=np.asarray(q_now,float).copy()
        for idx,deg in moves:
            q_to[idx]+=np.radians(deg)
            lo,hi=[(arm.m.jnt_range[j]) for j in range(arm.m.njnt) if arm.m.jnt_qposadr[j]==idx][0]
            if not lo<=q_to[idx]<=hi: raise ValueError('re-look move outside joint range')
        self.angles,self.ff=arm.bank([np.asarray(q_now,float),q_to])
    def step(self,joints,rates,imu,dt=.001):
        a=self.arm
        sensed=np.asarray(joints,float)[a.order]; qd=np.asarray(rates,float)[a.order]
        if _matrix(np.asarray(imu,float))[2,2]<.94:
            self.fail='pelvis tilt limit'; self.state='fail'
            return np.zeros(43)
        self.t+=dt
        u=min(1.,self.t/RELOOK_DURATION); s=(3.-2.*u)*u*u
        target=self.angles[0]+s*(self.angles[1]-self.angles[0]); ff=self.ff[0]+s*(self.ff[1]-self.ff[0])
        cmd=np.clip(ff+a.kp*(target-sensed)-a.kd*qd,-a.limit,a.limit)
        if self.t>=RELOOK_DURATION:
            ok=np.abs(sensed-self.angles[1]).max()<RELOOK_TOL and np.abs(qd).max()<RELOOK_RATE
            self.held=self.held+dt if ok else 0.
            if self.held>=RELOOK_HOLD:self.state='settled'
            elif self.t>=RELOOK_DURATION+RELOOK_TIMEOUT:
                self.fail='look settle timeout'; self.state='fail'
        return cmd

@dataclass(frozen=True, slots=True)
class Sample:
    t: float
    joints: np.ndarray
    rates: np.ndarray
    gyro: np.ndarray
    accel: np.ndarray
    rgb: np.ndarray|None=None
    depth: np.ndarray|None=None
    frame_s: float|None=None
    # Two scalars: normal force on the right index and thumb distal pads (N). Docked grasp runs only.
    tactile: np.ndarray|None=None
    # Dock wrist depth (flag inhand_dock, opt-in): one frame after 'Destination dock ready'. Never sent otherwise.
    wrist_depth: np.ndarray|None=None
    wrist_frame_s: float|None=None

class Controller:
    def __init__(self,root,order,lib,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None):
        self.root=Path(root)
        settings=settings or settings_for({})
        self.relook=settings['relook'];self.relook_max=settings['relook_max'];self.index_clear=settings['index_clear'];self.left_rest=settings['left_rest']
        # Amendment 4l selection ('4l' or None). None is the default estimator; the policy never reads truth.
        self.selection=selection
        self.cam=cam  # in-hand camera (Amendment 4); the head is the default
        # Amendment 4c calibration X and Sigma_X (policy input, from the registered procedure) and the
        # Amendment 4f causal filter. Both are off unless the wrist configuration is selected.
        self.calibration=calibration
        self.filter=WindowFilter() if issue else None
        self.turn_profile=turn
        self.force=force  # dev-only (Amendment 3); None in every default run
        self.slot=order['source']
        self.nom=dock_qpos(self.root,self.slot)
        self.imu=self.nom[3:7].copy()
        self.t=0.
        self.lib=lib
        self.observed=False
        self.hold=Pick(self.root,self.slot,None,[],start=self.nom,left_roll=self.left_rest)
        self.pick=None
        self.retries=0
        self.recapture_pending=False
        self.relooks=0
        self.look=None
        self.looks=[]
        self.info={'samples':lib['count'],'library':len(lib['candidates']),'ranked':0,
                   'candidate':None,'reason':'','confidence':None,'rejected':[]}
        self.in_hand_hist=[]
    def in_hand(self,obs):
        """Read-only in-hand estimate from encoders and one depth frame. Never alters the command.
        With the wrist configuration the raw estimate also goes through the Amendment 4f filter; the
        issued estimate is information only and is returned beside the raw result."""
        prior=np.linalg.inv(np.asarray(self.pick.candidate['T_part_hand'],float))
        result=estimate_in_hand(self.root,self.cam,obs.depth,obs.joints,prior,
                                cad_path(self.root,self.slot),obs.t-obs.frame_s,calibration=self.calibration,
                                selection=self.selection)
        self.info['in_hand']=result
        if self.filter is None:
            return result
        issued=self.filter.update(obs.frame_s,np.asarray(result['T_wrist_part']) if result['ok'] else None)
        if issued is not None:
            issued=dict(t=issued['t'],T=issued['T'].tolist(),n=issued['n'],spread_mm=issued['spread_mm'])
        return result,issued
    def observe(self,obs):
        self.observed=True
        self.recapture_pending=False
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.frame_s)
        result=estimate(obs.rgb,obs.depth,spec)
        self.info.update(confidence=result.get('confidence',0.),vision=result)
        if not result['ok']:
            if self.relook and result['reason']==REFUSAL_REASON and self.pick is None and self.relooks<self.relook_max:
                self.relooks+=1
                self.looks.append(dict(look=self.relooks,t_refusal=round(obs.t,4),split_mm=result.get('split_mm'),
                                       sigma_y_mm=result.get('sigma_y_mm'),elapsed_ms=result.get('elapsed_ms'),
                                       t_move_start=round(obs.t,4)))
                self.info['looks']=self.looks
                self.look=WaistLook(self.hold.arm,q,RELOOK_MOVES[self.relooks-1])
                return
            self.info['reason']=result['reason']
            return
        T=np.linalg.inv(spec['T_camera_rack'])@np.asarray(result['T_camera_part'])
        self.info['estimated_pose']=T.tolist()
        options=rank(self.lib,T,limit=max(8,len(self.lib['candidates'])))
        # Within half a point of the best fully drawn fixture grip, prefer more
        # available closure to take up small tracking errors on long withdrawals.
        if options and options[0].get('bench_full'):
            cutoff=options[0]['sort_score']-.5
            options.sort(key=lambda c:(c.get('bench_full') and c['sort_score']>=cutoff,
                                      c.get('closure_allowance_rad',0.) if c['sort_score']>=cutoff else 0.,
                                      c['sort_score']),reverse=True)
        if self.force:
            options=[c for c in options if c['id']==self.force]
            self.info['forced']=self.force
        self.info['ranked']=len(options)
        if not options:
            self.info['reason']=(f'forced candidate {self.force} not in ranked options' if self.force
                                 else 'No collision-free grasp in this library')
            return
        # A retry re-plans from the measured configuration, so the approach starts where the hand is.
        self.pick=Pick(self.root,self.slot,T,options,start=(q if (self.retries or self.relooks) else self.nom),index_clear=self.index_clear,turn=self.turn_profile,left_roll=self.left_rest)
        self.pick.retry_enabled=(self.retries==0)
        self.info['rejected']=self.pick.rejected
        if self.index_clear>0:self.info['index_clearance']=dict(self.pick.clearance or {},plan_s=round(self.pick.plan_s,3),rejected=[r['reason'] for r in self.pick.rejected][:3])
        self.info['turn']=self.pick.turn
        c=self.pick.candidate
        if c is None:self.info['reason']=self.pick.hold_reason
        else:self.info['candidate']=c['id']
    def verify_exit(self,obs):
        # Bound the unseen end even if grip feedback is positive. The grasp
        # transform is a hypothesis only. It is never proof of retention.
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.frame_s)
        s,part,path,T=_inputs(spec)
        arm=self.pick.arm
        arm.d.qpos[:]=q
        mj.mj_kinematics(arm.m,arm.d)
        wrist=arm.d.body('right_wrist_yaw_link')
        H=np.eye(4);H[:3,:3]=wrist.xmat.reshape(3,3);H[:3,3]=wrist.xpos
        A=H@np.linalg.inv(np.asarray(self.pick.candidate['T_part_hand']))
        V,_,_=_cad(path)
        rear=float((V@A[0,:3]).max()+A[0,3])
        _,points=mask_points(obs.rgb,obs.depth,s,T,intrinsics(obs.depth.shape))
        reason=('Far end still inside the source opening' if rear>-.025 else
                'Opening still occupied or occluded' if len(points)>45 else
                'Grip and full clearance need independent confirmation')
        self.info['exit_check']=dict(projected_rear_mm=round(rear*1000,1),
                    opening_samples=len(points),cleared=False,reason=reason)
        self.info['reason']=reason

    def tick(self,obs):
        if not isinstance(obs,Sample) or obs.t<self.t or obs.t-self.t>.01:
            raise ValueError('Invalid observation or sensor clock')
        if obs.t>self.t:mj.mju_quatIntegrate(self.imu,obs.gyro,obs.t-self.t)
        self.t=obs.t
        if obs.rgb is not None and (not self.observed or self.recapture_pending):self.observe(obs)
        elif obs.rgb is not None and obs.depth is not None and self.pick and self.pick.candidate is not None:
            self.verify_exit(obs)
            return None,'Check extraction',self.pick.grip_effort,self.info['reason'],self.info
        if self.look is not None:
            cmd=self.look.step(obs.joints,obs.rates,self.imu)
            if self.look.state=='settled':
                self.looks[-1]['t_settled']=round(obs.t,4)
                self.looks[-1]['move_settle_s']=round(self.look.t,4)
                self.look=None
                self.recapture_pending=True
                self.info['looks']=self.looks
                return cmd,'Look settled',0.,self.info['reason'],dict(self.info,recapture_request=True)
            if self.look.state=='fail':
                self.info['reason']=self.look.fail; self.look=None
                return cmd,'Look failed',0.,self.info['reason'],self.info
            return cmd,'Look move',0.,'',self.info
        policy=self.pick or self.hold
        cmd=policy.step(obs.joints,obs.rates,self.imu,.001,obs.tactile)
        phase=policy.phase if self.pick else 'Settle at source'
        if self.pick and self.pick.done:self.info['reason']=self.pick.reason
        if self.pick and self.pick.done and self.pick.reason=='index pad contact: retry':
            # One retry: ask the engine for a fresh head image, then re-observe and re-plan.
            self.retries+=1
            self.recapture_pending=True
            self.info['retry_t']=round(obs.t,4)
            return np.zeros(43),'Retry approach',float(policy.grip_effort),self.info['reason'],{'recapture_request':True}
        # Depth-only frames during the hold: an information output. The command is unchanged.
        if obs.rgb is None and obs.depth is not None:
            if self.pick and self.pick.candidate is not None and self.pick.phase=='hold for visual check':
                out=self.in_hand(obs)
            else:
                result=refused(self.cam,'outside hold phase' if self.pick and self.pick.candidate is not None
                               else 'no grasp candidate')
                self.info['in_hand']=result
                out=(result,None) if self.filter is not None else result
            if self.filter is None:
                return cmd,phase,float(policy.grip_effort),self.info['reason'],{'in_hand':out}
            result,issued=out
            return cmd,phase,float(policy.grip_effort),self.info['reason'],{'in_hand':result,'in_hand_issued':issued}
        return cmd,phase,float(policy.grip_effort),self.info['reason'],self.info if obs.rgb is not None else None

class Mission:
    """The estimated pose and the current encoder stance cross the walk-to-pick boundary."""
    def __init__(self,root,order,lib,weights=None,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None,transfer=None,dock_inhand=None):
        self.last_tick=self.last_image=None
        self.dock_inhand=dock_inhand   # opt-in: dict(calibration=...) for the dock wrist estimate; None otherwise
        self.pick=Controller(root,order,lib,settings,turn,force,cam,calibration,issue,selection)
        self.left_rest=self.pick.left_rest   # the walk approach plans the same held roll
        self.approach=None
        # Transfer (opt-in, trimstack.carry): after the hold, the navigation skill carries the part to the destination.
        # The navigation object is built here, before 'ready'. Its skill networks load when the carry starts.
        self.transfer=transfer
        self.carry=None
        self.source=order['source']
        # S0-GB: the estimator sees every sample from the first tick, before pick, approach or carry exist.
        self._glb=_gyro_bias.LegChainBias(_motion_model(Path(root))) if _GLB_MODE=='legchain' else None
        self._glb_bias=None; self._glb_n=0; self._glb_frozen=False; self.glb_events=[]
        self._glb_q0=None; self._glb_raw=[]   # raw samples kept until Carry starts, to re-integrate the attitude seed
        self._glb_last_ok=None
        self._glb_wins=[]; self._glb_dropped=[]; self._glb_state=None
        self.order_public=order
        if transfer:
            from .carry import TransferMission
            if os.environ.get('TRIM_CHAR'):     # loaded characterisation (development): back out, one scripted segment, hold
                from .char_mission import CharMission as TransferMission
            self.nav=TransferMission(root,weights,dest_slot=transfer)
        elif weights:
            from .approach_align import AlignedApproach as Approach
            self.approach=Approach(root,order['source'],Path(weights),left_roll=self.left_rest)
    @staticmethod
    def _add_packet(out,extra):
        cmd,phase,effort,reason,packet=out
        merged=dict(packet or {})
        for k,v in extra.items():
            merged[k]=dict(merged[k],**v) if isinstance(v,dict) and isinstance(merged.get(k),dict) else v
        return cmd,phase,effort,reason,merged
    def _carry_out(self,out):
        """Attach the one-shot dock wrist estimate (if any) to the packet the engine reads."""
        pend=self.carry.dock_pending
        wrist=bool(getattr(self.carry,'wrist_out',False))
        if wrist:self.carry.wrist_out=False
        if pend is None and not wrist:return out
        if pend is not None:self.carry.dock_pending=None
        cmd,phase,effort,reason,packet=out
        extra=dict(packet or {})
        if pend is not None:extra['dock_in_hand']=pend
        if wrist:extra['wrist_request']=True
        return cmd,phase,effort,reason,extra
    def feed_truth(self,truth):
        """Harness-only (S0-15 insert mode): diagnostic truth (W, pelvis pos, pelvis quat) for the insert arm. Refused unless the
        carry runs in insert mode. Not a sensor sample: the policy's sensor contract (validate) is unchanged."""
        if self.carry is None or not getattr(self.carry,'_insert_mode',False):
            raise ValueError('harness truth refused: the carry does not run in TRIM_INSERT_CONT=insert')
        self.carry.feed_truth(truth)

    def _glb_step(self,obs):
        """S0-GB: leg-chain gyro bias, one source. The estimator runs from the first sample until the Carry starts; the bias
        in effect then is frozen (_glb_freeze) and is the only bias used, both for the carry's attitude seed and for every
        later sample. Each valid window, each dropped or refused window and the freeze are named events in glb_events (run record).
        Approach mode (a walk from construction) is refused on the first sample."""
        if self._glb_q0 is None:
            if self.approach is not None:
                raise ValueError('TRIM_GYRO_BIAS=legchain is not supported in approach mode (the walk starts at construction)')
            self._glb_q0=np.array(self.pick.imu,float)
        if self.carry is None:
            self._glb_raw.append((float(obs.t),np.array(obs.gyro,float)))
        self._glb.push(obs.joints,obs.gyro)
        self._glb_n+=1
        if not self._glb_frozen and self._glb_n%100==0:
            est=self._glb.estimate()
            if est['ok']:
                self._glb_wins.append((float(obs.t),np.asarray(est['bias'],float),np.asarray(est['se'],float)))
                d=_gyro_bias.decide(self._glb_wins)
                for x in d['dropped']:
                    key=x.split(':')[0]
                    if key not in self._glb_dropped:
                        self._glb_dropped.append(key); self.glb_events.append([round(obs.t,3),'gyro bias window dropped: %s'%x])
                if d['bias'] is not None:
                    self._glb_bias=np.asarray(d['bias'],float); self._glb_last_ok=round(float(d['t_newest']),3)
                    self._glb_state=d
                    if d['route']=='single':
                        self.glb_events.append([round(obs.t,3),'gyro bias route SINGLE WINDOW (newest window passing its noise limit, t=%s s): applied value (rad/s) %s, standard error %.4f deg/s'%(self._glb_last_ok,np.round(self._glb_bias,6).tolist(),np.degrees(d['sigma'].max()))])
                    else:
                        self.glb_events.append([round(obs.t,3),'gyro bias route FILTER (no window passes its noise limit): %s; applied value (rad/s) %s, sigma %.4f deg/s, expected heading error at the stop %.2f deg (2 sigma, %.0f s), windows used %s; assumes the windows are independent'%(d['status'],np.round(self._glb_bias,6).tolist(),np.degrees(d['sigma'].max()),d['expected_heading_err_deg'],_gyro_bias.T_DESIGN_S,[round(u,3) for u in d['used']])])
            elif est['reason']!='window not full':
                self.glb_events.append([round(obs.t,3),'gyro bias window refused: %s'%est['reason']])
        return _gyro_bias.corrected_obs(obs,self._glb_bias)

    def _glb_freeze(self,t):
        """Called when the Carry is created: the bias in effect becomes the only bias. No valid window: a named event, and no
        correction is applied from then on (the run is not reported as corrected)."""
        if self._glb is None or self._glb_frozen:
            return
        self._glb_frozen=True
        if self._glb_bias is None:
            self.glb_events.append([round(t,3),'gyro bias: NO VALID WINDOW - raw gyro used, not corrected'])
        else:
            g=self._glb_state
            if g['route']=='single':
                txt='gyro bias frozen at carry start: SINGLE WINDOW (t=%s s); applied value (rad/s) %s; standard error %.4f deg/s'%(self._glb_last_ok,np.round(self._glb_bias,6).tolist(),np.degrees(g['sigma'].max()))
            else:
                txt='gyro bias frozen at carry start: FILTER (%s); applied value (rad/s) %s; sigma %.4f deg/s; expected heading error at the stop %.2f deg (2 sigma, %.0f s); newest window used ends %s s; windows used %s; dropped by the last decision %d; assumes the windows are independent'%(g['status'],np.round(self._glb_bias,6).tolist(),np.degrees(g['sigma'].max()),g['expected_heading_err_deg'],_gyro_bias.T_DESIGN_S,self._glb_last_ok,[round(u,3) for u in g['used']],len(g['dropped']))
            self.glb_events.append([round(t,3),txt])

    def _glb_seed(self):
        """The carry's attitude seed: the pick's own integration re-run from its start with the frozen bias removed (one source).
        No bias: the pick's own attitude, unchanged."""
        if self._glb is None or self._glb_bias is None or self._glb_q0 is None:
            return self.pick.imu
        q=self._glb_q0.copy()
        for (t0,_),(t1,g1) in zip(self._glb_raw[:-1],self._glb_raw[1:]):
            if t1>t0:
                mj.mju_quatIntegrate(q,g1-self._glb_bias,t1-t0)
        return q

    def tick(self,obs):
        validate(obs,self.last_tick)
        if self._glb is not None:
            obs=self._glb_step(obs)     # the one place the gyro is corrected: every consumer below reads this sample
        if obs.frame_s is not None:
            if self.last_image is not None and obs.frame_s <= self.last_image:
                raise ValueError('Repeated or reordered image')
            self.last_image=obs.frame_s
        self.last_tick=obs.t
        if self.carry is not None:
            return self._carry_out(self.carry.tick(obs))
        if self.transfer:
            cmd,phase,effort,reason,data=self.pick.tick(obs)
            p=self.pick.pick
            if p is not None and p.done and reason==HOLD_REASON_TRANSFER:
                from .carry import Carry
                self._glb_freeze(obs.t)
                self.carry=Carry(self.nav,p,self._glb_seed(),self.pick.root,self.source,obs.t,dock_inhand=self.dock_inhand,order=self.order_public,hold_joints=obs.joints)
                if self._glb is not None:
                    # Carry events are relative to its hold time: the pre-carry bias events are re-based onto it
                    self.carry.events.extend([[round(e[0]-self.carry.t_hold,3),e[1]] for e in self.glb_events])
                    # the 'carry' key routes the packet to the carry log (engine); without it the engine would take it as the observation record
                    gb_packet=dict(carry=dict(gyro_bias_events=[[round(e[0],3),e[1]] for e in self.glb_events]))
                    return self._carry_out(self._add_packet(self.carry.tick(obs),gb_packet))
                return self._carry_out(self.carry.tick(obs))
            return cmd,phase,effort,reason,data
        if self.approach:
            dock=self.approach
            cmd,phase,effort,reason,data=dock.tick(obs)
            if dock.ready and not reason:
                p=self.pick
                p.nom=dock.nom.copy()
                p.imu=dock.imu.copy()
                p.hold=Pick(p.root,p.slot,None,[],start=p.nom,left_roll=p.left_rest)
                p.t=obs.t
                self.approach=None
            return cmd,phase,effort,reason,({'dock':data} if data else None)
        return self.pick.tick(obs)

def run_policy(pipe,root,order,lib,weights=None,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None,transfer=None,dock_inhand=None):
    try:
        worker=Mission(root,order,lib,weights,settings,turn,force,cam,calibration,issue,selection,transfer=transfer,dock_inhand=dock_inhand)
        pipe.send('ready')
        while True:
            data=pipe.recv()
            if data is None:return
            if isinstance(data,dict) and 'harness_truth' in data:
                worker.feed_truth(data['harness_truth'])     # no reply: the next message is the sample it belongs to
                continue
            pipe.send(worker.tick(data))
    except EOFError:pass
    except Exception as e:
        pipe.send({'error':str(e)})
        raise
    finally:pipe.close()
