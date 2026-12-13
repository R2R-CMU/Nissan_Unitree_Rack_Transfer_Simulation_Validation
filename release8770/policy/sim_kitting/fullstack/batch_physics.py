"""A single floating G1 transfers individually identifiable, free rigid parts between racks."""
from __future__ import annotations

import argparse
from copy import deepcopy
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from ..physics.industrial_cell import make_workpiece
from ..physics.scene import PARTS, RACK_X, SHELF_Z, INDUSTRIAL_PITCH, _camera, nums
from .physics import HAND_ANGLES, RESULTS, make_scene
from .physics_deployment import DeploymentRackJob, SILL_FLEXION, SILL_OFFSET, SILL_WRIST

FAMILIES=('lh_upper_b_pillar','upper_hatch_finisher','back_door_finisher')
SOURCE_CENTERS=(-2.16,-1.08,0.)
TARGET_CENTERS=(2.02,3.10,4.18)
STOCK=(FAMILIES[2],FAMILIES[0],FAMILIES[1])*3
ORDER=((7,1),(8,2),(6,0),(4,4),(5,5),(3,3),(1,7),(2,8),(0,6))


def _copy_station(world,original,prefix,center,bank):
    item=deepcopy(original)
    item.set('pos',nums([0,center,0]))
    for node in item.iter():
        name=node.get('name')
        if name:
            suffix=name[len(prefix)+1:] if name.startswith(prefix+'_') else name
            node.set('name',f'{prefix}_b{bank}_{suffix}')
    world.append(item)


def cell_y(cell,centers):
    bank,slot=divmod(cell,3)
    return centers[bank]+(slot-1)*INDUSTRIAL_PITCH


def bank_centers(count):
    if count not in (3,5):
        raise ValueError('Use three or five units of each Nissan family.')
    return (tuple(round((i-count+1)*1.08,3) for i in range(count)),
            tuple(round(2.02+i*1.08,3) for i in range(count)))


def default_orders(banks):
    return tuple(((banks-1-bank)*3+col,bank*3+col) for bank in range(banks) for col in (1,2,0))


def make_batch_scene(stock=STOCK,seed=0,source_centers=SOURCE_CENTERS,target_centers=TARGET_CENTERS,grip_fixture='plain',arm_body_contact=False):
    from .nissan_parts import register_nissan_parts
    register_nissan_parts()
    from .batch_navigation import add_batch_navigation_fixtures
    if len(stock)!=len(source_centers)*3 or any(x not in PARTS for x in stock):
        raise ValueError('Supply exactly one registered workpiece family per source cell.')
    root=ET.fromstring(make_scene())
    world=root.find('worldbody')
    # The sensor rig is shared, while each marker must belong to its actual bank.
    for node in list(world):
        if node.get('name','').startswith('dock_tag_'):world.remove(node)
    world.remove(world.find("body[@name='part']"))
    for prefix,frame,centers in [('source','supply_cart_frame',source_centers),
                                 ('target','sequencing_dolly_frame',target_centers)]:
        rack=world.find(f"body[@name='{prefix}_rack']")
        visual=world.find(f"body[@name='{frame}']")
        world.remove(rack);world.remove(visual)
        for bank,center in enumerate(centers):
            _copy_station(world,rack,prefix,center,bank)
            _copy_station(world,visual,prefix,center,bank)
    # Shape, mass and collision envelope are supplied by the registered design.
    # The following transform is an initial condition only. All parts then share
    # the same gravity, friction, timestep and contact solver for the entire batch.
    rng=np.random.default_rng(seed)
    for flat,part_type in enumerate(stock):
        name=f'part_{flat+1:02d}'
        make_workpiece(world,name,part_type,cell_y(flat,source_centers))
        rigid=world.find(f"body[@name='{name}']")
        if grip_fixture=='keyed':
            # Optional physical prototype: 4 g slide stops on the sides of the
            # test boss. The stop and the shell have one rigid inertia. The only
            # connection between the hand and this assembly is solved contact.
            hx,hy,hz=PARTS[part_type]['half']
            for side in (-1,1):
                ET.SubElement(rigid,'geom',name=name+'_grip_stop_'+str(side),type='box',
                    pos=nums([0,side*(hy*.55+.002),0]),size=nums([hx+.010,.003,hz-.004]),
                    rgba='.43 .44 .44 1',mass='.002',group='3',contype='2',conaffinity='11',
                    friction='1.7 .015 .001',condim='4',solref='.008 1',solimp='.95 .995 .0005')
        elif grip_fixture!='plain': raise ValueError('Unknown physical grip fixture.')
        pos=np.fromstring(rigid.get('pos'),sep=' ')
        pos[:2]+=rng.uniform([-.004,-.005],[.004,.005])
        rigid.set('pos',nums(pos))
        rigid.set('euler',nums([0,0,rng.uniform(-.035,.035)]))
    middle=(source_centers[0]+target_centers[-1])/2
    distance=(target_centers[-1]-source_centers[0]+1.2)*1.25
    _camera(world,'batch_overview',[-distance,middle+.4,3.7],[.1,middle,.75])
    add_batch_navigation_fixtures(root,source_centers,target_centers)
    from .batch_labels import label_cells
    label_cells(root,source_centers,target_centers)
    if arm_body_contact:
        from .robot_self_contact import enable_arm_body_contacts
        enable_arm_body_contacts(root)
    return ET.tostring(root,encoding='unicode')


def _orders(sequence,stock):
    result=[]
    for raw in sequence:
        if isinstance(raw,dict):
            source=raw.get('source',raw.get('source_slot'))
            target=raw.get('target',raw.get('target_slot'))
        else:
            source,target=raw
        if type(source) is not int or type(target) is not int or not 0<=source<len(stock) or not 0<=target<len(stock):
            raise ValueError('Each order needs an available zero-based source and target cell.')
        result.append(dict(source=source,target=target,unit=f'part_{source+1:02d}',family=stock[source]))
    if not result or len({o['source'] for o in result})!=len(result) or len({o['target'] for o in result})!=len(result):
        raise ValueError('Orders need distinct source parts and empty destination cells.')
    return result


class BatchJob(DeploymentRackJob):
    def __init__(self,orders=None,seed=0,use_navigation=True,count=None,stock=None,units_per_family=3,grip_fixture='plain',arm_body_contact=False):
        self.source_centers,self.target_centers=bank_centers(units_per_family)
        self.stock=tuple(stock) if stock is not None else (FAMILIES[2],FAMILIES[0],FAMILIES[1])*units_per_family
        sequence=default_orders(units_per_family) if orders is None else tuple(orders)
        if count is not None:
            if type(count) is not int or not 1<=count<=len(sequence):raise ValueError('Invalid batch size.')
            sequence=sequence[:count]
        self.orders=_orders(sequence,self.stock)
        self.order_index=0
        self.completed_orders=[]
        self.attempted_orders=[]
        self.batch_events=[]
        self.grip_fixture=grip_fixture
        xml=self._make_scene(seed,grip_fixture,arm_body_contact)
        o=self.orders[0]
        layout=self._layout(o)
        super().__init__(o['family'],o['source']%3,o['target']%3,seed,use_navigation=False,
                         scene_xml=xml,layout=layout)
        self.body_ids={f'part_{i+1:02d}':self.model.body(f'part_{i+1:02d}').id for i in range(len(self.stock))}
        self.spawn_poses={name:self.data.xpos[bid].copy() for name,bid in self.body_ids.items()}
        self.stowed_arm=self.targetq[self.arm_a].copy()
        self.limits[1,1]=min(self.limits[1,1],.40)
        self.arm_neutral=self.stowed_arm.copy()
        self.arm_neutral[:4]=[.0,-.65,-.25,-.35]
        forearm={self.model.body('right_'+name+'_link').id for name in
                 ('elbow','wrist_yaw','wrist_pitch','wrist_roll')}
        trunk={self.model.body(n).id for n in ('pelvis','torso_link')}
        phys=self.model.geom_contype!=0
        arm=np.flatnonzero(np.isin(self.model.geom_bodyid,list(forearm))&phys)
        trunk_g=np.flatnonzero(np.isin(self.model.geom_bodyid,list(trunk))&phys)
        self.clear_pairs=np.array([(a,b) for a in arm for b in trunk_g])
        self.clear_radius=self.model.geom_rbound[self.clear_pairs].sum(axis=1)
        self.smallest_predicted_clearance=.07
        self.arm_reseeds=0
        self._audit_stock_contacts()
        self.frame_start=0.
        self.order_timeout=70.+18.*(self.target_centers[-1]-self.source_centers[0])
        self.batch_nav=use_navigation
        if use_navigation:
            from .batch_navigation import BatchNavigator
            self.nav=BatchNavigator(self.model,self.data,self.source_centers,self.target_centers,
                                    initial_pose=[-.25,self.source_y-.28,0.])
            self.nav.select_banks(o['source']//3,o['target']//3)
        self.job_foot_start=self.steps.copy()
        self.neighbor_max={name:0. for name in self.body_ids}
        self.evidence_start=0
        self._set_profile()
        self.final_evaluated=False
        self.departing=False

    def _make_scene(self,seed,grip_fixture,arm_body_contact):
        return make_batch_scene(self.stock,seed,self.source_centers,self.target_centers,grip_fixture,arm_body_contact)

    def _ik(self,xyz,yaw,seed_q=None):
        q=super()._ik(xyz,yaw,seed_q)
        if not hasattr(self,'stowed_arm'):
            return q
        # A warm-started redundant seven-joint arm can wind onto a crossed,
        # joint-limited branch during a long carry. Evaluate the actual FK of
        # both candidates and keep the dock-facing branch when it tracks better.
        def score(q):
            k=self.kin
            k.qpos[self.arm_q]=q
            mujoco.mj_kinematics(self.model,k)
            err=np.linalg.norm(k.site_xpos[self.tool_id]-xyz)
            turn=np.linalg.norm(k.site_xmat[self.tool_id].reshape(3,3)-yaw)
            centers=k.geom_xpos[self.clear_pairs[:,0]]-k.geom_xpos[self.clear_pairs[:,1]]
            nearby=np.linalg.norm(centers,axis=1)<self.clear_radius+.045
            clearance=min((mujoco.mj_geomDistance(self.model,k,a,b,.045,None)
                           for a,b in self.clear_pairs[nearby]),default=.045)
            return err+.07*turn+2.5*max(.025-clearance,0.)+.16*max(q[1]-.22,0.)
        a=score(q)
        if a>.025:
            for seed in (self.stowed_arm,self.arm_neutral):
                regular=super()._ik(xyz,yaw,seed)
                b=score(regular)
                if b<a-.008:
                    self.arm_reseeds+=1
                    q,a=regular,b
                    if a<.020:break
        return q

    def _audit_stock_contacts(self):
        m=self.model
        self.stock_body_lookup={b:n for n,b in self.body_ids.items()}
        self.hand_geom_side=np.zeros(m.ngeom,dtype=np.int8)
        self.stock_geom_unit=np.zeros(m.ngeom,dtype=np.int16)
        for g in range(m.ngeom):
            b=int(m.geom_bodyid[g]);n=m.body(b).name
            if n.startswith(('left_hand_','left_wrist_')):self.hand_geom_side[g]=1
            if n.startswith(('right_hand_','right_wrist_')):self.hand_geom_side[g]=2
            if b in self.stock_body_lookup:
                self.stock_geom_unit[g]=int(self.stock_body_lookup[b].split('_')[1])
        self.hand_stock_ticks=np.zeros((3,len(self.stock)+1),dtype=int)
        self.audit_steps=0
        self._after_substep=self._sample_stock_contacts

    def _sample_stock_contacts(self):
        self.audit_steps+=1
        contacts=self.data.contact.geom
        if not len(contacts):return
        hands=self.hand_geom_side[contacts].max(axis=1)
        units=self.stock_geom_unit[contacts].max(axis=1)
        mask=(hands>0)&(units>0)
        if mask.any():
            self.hand_stock_ticks[hands[mask],units[mask]]+=1

    def _layout(self,order):
        source,target=order['source'],order['target']
        return (order['unit'],f'source_b{source//3}',f'target_b{target//3}',
                cell_y(source,self.source_centers),cell_y(target,self.target_centers))

    @property
    def active(self):
        return self

    def _set_profile(self):
        props=PARTS[self.part_type]
        self.grasp_family=props.get('grip_profile',props.get('profile',self.part_type))
        if self.part_type=='back_door_finisher':self.grasp_family='sill_trim'
        self.hand_shut=np.array(list(HAND_ANGLES.values()))
        if self.grasp_family=='sill_trim':self.hand_shut=SILL_FLEXION.copy()
        self._normal_grip=self.hand_shut.copy()

    def _goto(self,phase):
        # Reuse actual boss geometry calibrated to the part family. The pose
        # and identity always refer to the requested physical object and slot.
        if phase=='reach_pre' and hasattr(self,'grasp_family'):
            if self.grasp_family=='sill_trim':
                self._aim(self.pick-self.rot@np.array([.023,-.008,0.]),self.rot)
            elif self.grasp_family=='air_duct':
                self.pick+=self.rot@np.array([0.,0.,.008])
        super()._goto(phase)

    def _acquire_retry_pose(self,ob):
        from .physics import rz
        R=rz(ob['yaw'])
        if self.grasp_family=='sill_trim':self._aim(np.array(ob['xyz']),R)
        else:
            self.rot=R
            self.pick=np.array(ob['xyz'])+R@np.array([.023,-.008,.008 if self.grasp_family=='air_duct' else 0.])

    def _select(self):
        o=self.orders[self.order_index]
        layout=self._layout(o)
        self.part_name,self.source_rack,self.target_rack,self.source_y,self.target_y=layout[:5]
        self.source_shelf_z,self.target_shelf_z=layout[5:7] if len(layout)>=7 else (SHELF_Z,SHELF_Z)
        self.source_slot,self.target_slot=o['source']%3,o['target']%3
        self.part_type=o['family'];self.part_body=self.body_ids[self.part_name]
        self.part_geoms=set(np.flatnonzero(self.model.geom_bodyid==self.part_body))
        self.dest=np.array([RACK_X,self.target_y,self.target_shelf_z+PARTS[self.part_type]['half'][2]])
        self.evidence_start=len(self.events)
        self.order_start_time=float(self.data.time)
        self.initial=self.data.xpos[self.part_body].copy()
        self.held_ticks=self.carry_ticks=0
        self.max_loaded_distance=self.max_lift=0.
        self.min_pelvis=float(self.data.qpos[2]);self.drop=self.target_contact=False
        self.robot_fixture_contacts.clear();self.peak_fixture_force.clear();self.nav_errors=[]
        self.loaded_footfalls=self.foot_counts_at_grasp=None
        self.job_foot_start=self.steps.copy()
        self.passage=self._passage()
        self.rot=np.eye(3)
        self.proved=False;self.retries=0;self.handoff_reason=None
        self.touch_window=[];self.lift_readings=[];self.loss_time=0.
        self._set_profile()
        self.status='running'
        if self.nav:self.nav.select_banks(o['source']//3,o['target']//3)
        self._goto('walk_to_source')

    def _snapshot_order(self):
        result=super().summary()
        result['events']=self.events[self.evidence_start:].copy()
        result['order_duration_s']=float(self.data.time-self.order_start_time)
        result['slot_source'],result['slot_target']=self.orders[self.order_index]['source'],self.orders[self.order_index]['target']
        result['unit_id']=self.part_name
        result['foot_landings']=(self.steps-self.job_foot_start).tolist()
        return result

    def step(self):
        if self.final_evaluated:return
        super().step()
        if hasattr(self.step_fn,'control_cycle'):self._sample_stock_contacts()
        for unit,bid in self.body_ids.items():
            if unit==self.part_name or any(r['unit_id']==unit for r in self.completed_orders):continue
            shift=np.linalg.norm(self.data.xpos[bid]-self.spawn_poses[unit])
            self.neighbor_max[unit]=max(self.neighbor_max[unit],float(shift))
        if self.status=='running':return
        if self.departing:
            self.departing=False
            if self.status=='aisle_ready':
                self.order_index+=1
                self._select()
            else:
                self.batch_events.append(dict(t=float(self.data.time),type='departure_failed',reason=self.phase))
                self.final_evaluated=True
            return
        result=self._snapshot_order()
        self.attempted_orders.append(result)
        if result['success']:
            self.completed_orders.append(result)
            self.batch_events.append(dict(t=float(self.data.time),type='deposited',
                                          unit=self.part_name,target=self.orders[self.order_index]['target']))
        if result['success'] and self.order_index+1<len(self.orders):
            # Leave the old bank with the wrist under control before walking
            # across to the next one. The arm, feet and gait retain continuity.
            self.departing=True
            self.status='running'
            self.egress_quat=np.empty(4)
            mujoco.mju_mat2Quat(self.egress_quat,self.rot.ravel())
            if self.egress_quat[0]<0:self.egress_quat*=-1
            self._goto('return_to_aisle')
        else:
            self.final_evaluated=True
            if self.status=='complete' and not result['success']:self.status='operator_required'

    def inventory(self):
        """Classify actual body positions and supporting contacts, independent of job state."""
        m,d=self.model,self.data
        shelves={}
        for station,centers in [('source',self.source_centers),('target',self.target_centers)]:
            for b in range(len(centers)):
                shelves[m.geom(f'{station}_b{b}_shelf').id]=(station,b)
        standing={}
        for c in d.contact[:d.ncon]:
            a,b=map(int,c.geom)
            for shelf,other in ((a,b),(b,a)):
                if shelf in shelves:standing[int(m.geom_bodyid[other])]=shelves[shelf]
        cells={key:[None]*(3*len(centers)) for key,centers in [('source',self.source_centers),('target',self.target_centers)]}
        parts=[]
        for i,(unit,bid) in enumerate(self.body_ids.items()):
            pos=d.xpos[bid];where=standing.get(bid)
            station,cell=None,None
            spawn_pending=False
            if where is None and d.time<.060 and np.linalg.norm(pos-self.spawn_poses[unit])<.005:
                # At initialization the feeder has a 2 mm free-fall settling gap.
                # Preserve its surveyed source location and distinguish the gap
                # from a positively supported destination placement.
                where=('source',i//3)
                spawn_pending=True
            if where is not None:
                station,bank=where
                midpoint=(self.source_centers if station=='source' else self.target_centers)[bank]
                local=int(np.rint((pos[1]-midpoint)/INDUSTRIAL_PITCH))+1
                if 0<=local<=2 and abs(pos[0]-RACK_X)<.16:
                    cell=bank*3+local
                    cells[station][cell]=unit
                else:station=None
            parts.append(dict(unit=unit,family=self.stock[i],station=station,cell=cell,
                              support_confirmed=(where is not None and not spawn_pending),xyz_m=pos.tolist()))
        return {**cells,'parts':parts}

    def summary(self):
        inv=self.inventory()
        correct=sum(inv['target'][o['target']]==o['unit'] for o in self.orders)
        return dict(success=bool(self.final_evaluated and correct==len(self.orders) and len(self.completed_orders)==len(self.orders)),
                    status=self.status,final_phase=self.phase,t=round(float(self.data.time),3),
                    orders=self.orders,orders_requested=len(self.orders),orders_attempted=len(self.attempted_orders),
                    completed=len(self.completed_orders),correctly_occupied_targets=correct,seed=self.seed,
                    source_occupied=sum(x is not None for x in inv['source']),target_occupied=sum(x is not None for x in inv['target']),
                    active=self.part_name,grip_fixture=self.grip_fixture,source_cells=len(inv['source']),target_cells=len(inv['target']),
                    full_physics_worlds=1,physics_resets=0,gait_resets=0,inventory=inv,
                    transfers=self.attempted_orders,batch_events=self.batch_events,
                    maximum_unrequested_part_displacement_m=self.neighbor_max,
                    optical_fixes=self.nav.fixes if self.nav else 0,
                    families=list(dict.fromkeys(self.stock)),all_foot_landings=self.steps.tolist(),
                    ik_branch_recoveries=self.arm_reseeds,
                    hand_stock_contact_audit=dict(samples=self.audit_steps,
                        sample_rate_hz=50 if hasattr(self.step_fn,'control_cycle') else 500,
                        left_by_unit=self.hand_stock_ticks[1,1:].tolist(),
                        right_by_unit=self.hand_stock_ticks[2,1:].tolist()))


def run(out,count=None,seed=0,use_navigation=True,orders=None,stepper=None,units_per_family=3,grip_fixture='plain',arm_body_contact=False,job_factory=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    factory=BatchJob if job_factory is None else job_factory
    batch=factory(orders,seed,use_navigation,count=count,units_per_family=units_per_family,grip_fixture=grip_fixture,arm_body_contact=arm_body_contact)
    if stepper:batch.step_fn=stepper(batch.model,batch.data)
    (out/'scene.xml').write_text(batch.xml)
    states=[];last=None
    try:
        while True:
            order=batch.orders[batch.order_index]
            states.append((batch.data.time,batch.data.qpos.copy(),batch.data.ctrl.copy(),batch.phase,
                           batch.order_index,batch.part_name,order['source'],order['target']))
            if last!=(batch.order_index,batch.phase):
                print(f'{batch.data.time:7.3f}  {batch.order_index+1}/{len(batch.orders)}  {batch.part_name}  {batch.phase}',flush=True)
                last=(batch.order_index,batch.phase)
            if batch.final_evaluated:break
            batch.step()
        fields=('time','qpos','ctrl','phase','order_index','active_part','source_slot','target_slot')
        np.savez_compressed(out/'trajectory.npz',**{k:np.asarray(v) for k,v in zip(fields,zip(*states))})
        result=batch.summary()
        (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        print('Batch:',result['completed'],'of',result['orders_requested'],batch.status,flush=True)
        return result
    finally:
        if batch.nav:batch.nav.close()
        if hasattr(batch,'close'):batch.close()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=RESULTS/'batch-native')
    p.add_argument('--count',type=int)
    p.add_argument('--units-per-family',type=int,choices=(3,5),default=3)
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('--grip-fixture',choices=('plain','keyed'),default='plain',help='4 g physical side stops on the grasp boss when keyed is selected.')
    p.add_argument('--arm-body-contact',action='store_true',help='Enable nonadjacent arm, torso and hip contacts in the physical model.')
    p.add_argument('--known-pose',action='store_true',help='Simulation-pose ablation; default uses camera navigation.')
    a=p.parse_args()
    run(a.out,a.count,a.seed,use_navigation=not a.known_pose,units_per_family=a.units_per_family,grip_fixture=a.grip_fixture,arm_body_contact=a.arm_body_contact)
