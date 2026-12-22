"""This process never receives a plant model, base or part poses, contacts, or evaluator data."""
from dataclasses import dataclass
from time import perf_counter
from pathlib import Path
import os
import numpy as np
import mujoco as mj
from .job import read,sha
from .motion import Pick,observe_qpos as dock_qpos,INDEX_CLEAR_M,_matrix,check_insert_pull,board_clearance
from .vision import make_spec,estimate,mask_points,intrinsics,_inputs,_cad,_design
from .grasps import rank
from .sensor_contract import validate
from .inhand import estimate_in_hand,refused
from .inhand_filter import WindowFilter

def cad_path(root,slot):
    slots,parts=_design(str(Path(root).resolve()))
    return str(Path(root)/parts[slots[slot]['part']]['visual'])

# Amendment 8 re-look. Off unless TRIM_RELOOK=1. Triggered only by the half-surface refusal, before any pick.
# Each look is an executed waist move (50-vector indices: 19 waist yaw, 21 waist pitch), then a settle test.
RELOOK=os.environ.get('TRIM_RELOOK','0')=='1'

def drop_vote_leftover(obs):
    """A sample with its camera images removed (NOTES 55.17, reviewer blocking item): used for vote frames that arrive
    after the first look has been decided, so they never reach verify_exit."""
    from dataclasses import replace
    return replace(obs,rgb=None,depth=None)

def settings_for(config):
    # Explicit per-trial settings. Keys absent from the config fall back to the dev env knobs,
    # so older recorded runs replay under the same conditions as before.
    relook=bool(config.get('relook',RELOOK))
    relook_max=int(config.get('relook_max',RELOOK_MAX)) if relook else 0
    if not 0<=relook_max<=len(RELOOK_MOVES):raise ValueError('relook_max must be 0 to %d'%len(RELOOK_MOVES))
    out=dict(relook=relook,relook_max=relook_max,index_clear=float(config.get('index_clear',INDEX_CLEAR_M)))
    # Dev flag observe_frames (NOTES 55.17), default 1 = off: multi-frame vote for the first head estimate. Recorded
    # only when above 1, so flag-off configs produce the same settings as before.
    if int(config.get('observe_frames',1))>1:
        from .first_vote import vote_ticks
        vote_ticks(0,config['observe_frames'])        # validates the range
        if not config.get('depth',True):raise ValueError('observe_frames needs depth (not RGB-only)')
        if relook:raise ValueError('observe_frames is not combined with the waist re-look')
        if config.get('walk'):raise ValueError('observe_frames is for the docked observe, not --walk')
        out['observe_frames']=int(config['observe_frames'])
    # Dev flag insert_pull (metres, default off): recorded only when set, so flag-off configs are unchanged.
    if config.get('insert_pull') is not None:out['insert_pull']=check_insert_pull(config['insert_pull'])
    return out
BOARD_RANK_WALL_S=20.    # board_rank (dev flag shelf_regrasp): no further plan is started after this (s)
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

class Controller:
    def __init__(self,root,order,lib,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None):
        self.root=Path(root)
        settings=settings or settings_for({})
        self.relook=settings['relook'];self.relook_max=settings['relook_max'];self.index_clear=settings['index_clear']
        self.insert_pull=settings.get('insert_pull')
        # Dev flag shelf_regrasp only (default absent): hand-to-rack clearance over the loaded plan phases.
        self.hand_rack_clear=settings.get('hand_rack_clear')
        # Dev flag shelf_regrasp only (default absent): rank feasible plans by hand-to-board clearance (board_rank).
        self.board_rank=int(settings.get('board_rank') or 0)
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
        self.observe_frames=int(settings.get('observe_frames',1))   # NOTES 55.17 (1 = off)
        self._frames=[]
        self._vote_done=None
        self.hold=Pick(self.root,self.slot,None,[],start=self.nom)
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
    def _vote_step(self,obs,spec):
        """Multi-frame vote for the first head estimate (dev flag observe_frames, NOTES 55.17 and 55.17a). Frames are
        collected in order; each group of observe_frames frames is estimated by the committed vision.estimate and
        decided by first_vote.decide. Group 2 is used only when group 1 has no majority. Returns (spec, result) when
        decided, or refused after both groups; None while frames are still being collected."""
        from . import first_vote as FV
        from .first_vote import decide
        self._frames.append((obs,spec))
        n=self.observe_frames
        rec=self._vote_rec=getattr(self,'_vote_rec',[])
        for g0 in (0,n):
            if len(self._frames)<g0+n:
                break
            if len(rec)>g0//n:
                # group already evaluated on an earlier call (group 1 without majority): not estimated again
                if rec[g0//n]['decided']:
                    return self._vote_done
                continue
            group=self._frames[g0:g0+n]
            tic=perf_counter()
            res=[estimate(o.rgb,o.depth,sp) for o,sp in group]
            secs=perf_counter()-tic
            poses=[(np.linalg.inv(np.asarray(sp['T_camera_rack']))@np.asarray(r['T_camera_part'])) if r['ok'] else None
                   for (o,sp),r in zip(group,res)]
            d=decide(poses,n)
            rec.append(dict(group=g0//n+1,t=[round(o.t,4) for o,_ in group],ok=[bool(r['ok']) for r in res],
                            reasons=[r['reason'] for r in res],size=d['size'],sizes=d['sizes'],decided=d['decided'],
                            index=d['index'],spread_rot_deg=d['spread_rot_deg'],spread_trans_mm=d['spread_trans_mm'],
                            spread_axis_mm=d['spread_axis_mm'],estimator_s=round(secs,3)))
            if d['decided']:
                ref=group[0][1]
                r=dict(res[d['index']])
                rec[-1].update(rot_lim_deg=FV.ROT_LIM_DEG,trans_lim_mm=1000*FV.TRANS_LIM_M,members=d['members'],
                               poses=[None if P is None else np.round(P,6).tolist() for P in poses])
                r['T_camera_part']=(np.asarray(ref['T_camera_rack'])@d['mean']).tolist()   # primary: mean of the clique
                r['vote']=rec
                self.info['vote']=rec
                self._vote_done=(ref,r)
                return ref,r
        self.info['vote']=rec
        if len(self._frames)<2*n:
            return None
        first=self._frames[0][1]
        return first,dict(ok=False,T_camera_part=None,confidence=0.,frame_s=float(first['frame_s']),source='G1 head',
                          method='vote',reason='vote: no majority',vote=rec)

    def _is_vote_leftover(self,obs):
        """True for a sample at one of the 2N vote ticks (first look + 0.1 s steps) once the vote has been decided."""
        if getattr(self,'_vote_done',None) is None or not self._frames:return False
        j=round((obs.t-self._frames[0][0].t)/0.1)
        return 0<=j<2*self.observe_frames and abs(obs.t-(self._frames[0][0].t+0.1*j))<5e-4

    def observe(self,obs):
        q=self.nom.copy();q[3:7]=self.imu;q[7:]=obs.joints
        spec=make_spec(self.root,self.slot,q,obs.t,obs.frame_s)
        result=None
        if self.observe_frames>1 and not self.recapture_pending:
            decided=self._vote_step(obs,spec)
            if decided is None:
                return          # frames still being collected; the first look is not yet taken
            spec,result=decided
        self.observed=True
        self.recapture_pending=False
        if result is None:result=estimate(obs.rgb,obs.depth,spec)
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
        if self.board_rank:
            self.pick=self._board_ranked(T,options,dict(start=(q if (self.retries or self.relooks) else self.nom),index_clear=self.index_clear,turn=self.turn_profile,insert_pull_m=self.insert_pull,
                     **({'hand_rack_clear_m':self.hand_rack_clear} if self.hand_rack_clear is not None else {})))
        else:
            self.pick=Pick(self.root,self.slot,T,options,start=(q if (self.retries or self.relooks) else self.nom),index_clear=self.index_clear,turn=self.turn_profile,insert_pull_m=self.insert_pull,
                     **({'hand_rack_clear_m':self.hand_rack_clear} if self.hand_rack_clear is not None else {}))
        self.pick.retry_enabled=(self.retries==0)
        self.info['rejected']=self.pick.rejected
        if self.index_clear>0:self.info['index_clearance']=dict(self.pick.clearance or {},plan_s=round(self.pick.plan_s,3),rejected=[r['reason'] for r in self.pick.rejected][:3])
        self.info['turn']=self.pick.turn
        c=self.pick.candidate
        if c is None:self.info['reason']=self.pick.hold_reason
        else:self.info['candidate']=c['id']
    def _board_ranked(self,T,options,kw):
        # Dev flag shelf_regrasp only: plan the ranked options, set each planned candidate aside and plan the rest
        # again (at most board_rank plans); execute the plan whose hand stays farthest from the rack boards other
        # than the shelf the part rests on, over the guarded approach and close. A computed score: no floor and no
        # grasp IDs; ties keep the library order. The executed Pick is the one that was scored.
        rest,plans,t0=list(options),[],perf_counter()
        while len(plans)<self.board_rank and (rest or not plans) and perf_counter()-t0<BOARD_RANK_WALL_S:
            p=Pick(self.root,self.slot,T,rest,**kw)
            if p.candidate is None:
                if not plans:return p
                break
            score,where=board_clearance(p.arm,p.arm.ctx['start'] if p.arm.ctx else p.initial_qpos,p.path,T[:3,3])
            plans.append((score,-len(plans),p,where))
            gone={p.candidate['id']}|{r.get('id') for r in p.rejected}   # planned or refused: not planned again
            rest=[c for c in rest if c['id'] not in gone]
        best=max(plans,key=lambda x:x[:2])
        self.info['board_rank']=[dict(id=p.candidate['id'],clear_mm=round(1000*sc,2),where=w,chosen=p is best[2])
                                 for sc,_,p,w in plans]
        return best[2]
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
        # Dev flag observe_frames (NOTES 55.17): a vote frame that arrives after the vote was decided (the engine
        # clears its vote capture on the decision reply, so only frames already in flight arrive) is not an image for
        # the exit check; only samples at the vote ticks are stripped, and never during a recapture.
        if self.observe_frames>1 and not self.recapture_pending and self._is_vote_leftover(obs):
            obs=drop_vote_leftover(obs)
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
    def __init__(self,root,order,lib,weights=None,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None,shelf=None):
        self.last_tick=self.last_image=None
        self.approach=None
        if shelf is not None:
            # Dev flag shelf_regrasp (default off): docked only, SONIC weights for the step back and the public
            # near-CoM bank. Never combined with the walk approach.
            if weights:raise ValueError('shelf_regrasp is a docked sequence')
            from .shelf_regrasp import ShelfRegrasp
            self.pick=ShelfRegrasp(root,order,lib,settings,Path(shelf['weights']),shelf['bank'],turn=turn,force=force,cam=cam,
                                   calibration=calibration,issue=issue,selection=selection,stroke1=shelf.get('stroke1'),
                                   **({'regrasp_recentre':shelf['regrasp_recentre']} if shelf.get('regrasp_recentre') else {}),
                                   **({'release2_relax':True} if shelf.get('release2_relax') else {}),
                                   **({'recentre_again':True} if shelf.get('regrasp_recentre_again') else {}),
                                   **({'lateral_walls':True} if shelf.get('lateral_walls') else {}),
                                   **({'lateral_visible_face':True} if shelf.get('lateral_visible_face') else {}),
                                   **({'regrasp_squeeze':shelf['regrasp_squeeze']} if shelf.get('regrasp_squeeze') is not None else {}),
                                   **({'plan_dump':shelf['plan_dump']} if shelf.get('plan_dump') else {}))
            return
        self.pick=Controller(root,order,lib,settings,turn,force,cam,calibration,issue,selection)
        if weights:
            from .approach_align import AlignedApproach as Approach
            self.approach=Approach(root,order['source'],Path(weights))
    def tick(self,obs):
        validate(obs,self.last_tick)
        if obs.frame_s is not None:
            if self.last_image is not None and obs.frame_s <= self.last_image:
                raise ValueError('Repeated or reordered image')
            self.last_image=obs.frame_s
        self.last_tick=obs.t
        if self.approach:
            dock=self.approach
            cmd,phase,effort,reason,data=dock.tick(obs)
            if dock.ready and not reason:
                p=self.pick
                p.nom=dock.nom.copy()
                p.imu=dock.imu.copy()
                p.hold=Pick(p.root,p.slot,None,[],start=p.nom)
                p.t=obs.t
                self.approach=None
            return cmd,phase,effort,reason,({'dock':data} if data else None)
        return self.pick.tick(obs)

def run_policy(pipe,root,order,lib,weights=None,settings=None,turn=None,force=None,cam='g1_head_rgb',calibration=None,issue=False,selection=None,shelf=None):
    try:
        worker=Mission(root,order,lib,weights,settings,turn,force,cam,calibration,issue,selection,shelf)
        pipe.send('ready')
        while True:
            data=pipe.recv()
            if data is None:return
            pipe.send(worker.tick(data))
    except EOFError:pass
    except Exception as e:
        pipe.send({'error':str(e)})
        raise
    finally:pipe.close()
