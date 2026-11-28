"""Right-handed kitting from horizontal cubbies into a perpendicular sequencing dolly."""
import numpy as np
from .batch_physics import BatchJob,FAMILIES
from .compact_cell import COLS,ROWS,SEQUENCE,TARGETS,cell,scene,world,local,YAW,PITCH,HEIGHT,slot_name
from .compact_navigation import CompactNavigator
from .physics import rz
from ..physics.scene import RACK_X
from ..physics.industrial_cell import MOUTH_X
from ..evaluation.passage import Opening,PassageAudit

# Fitted on Dex3 fingertip forward kinematics for the 38 mm pickup flange.
# Thumb opposes index and middle fingers above and below the flange midpoint.
FLANGE_FINGERS=np.array([.05466633754033577,-.3187694575358134,-1.4001159433921329,
                         .615706543904643,.8955047254475249,.5515317011194181,.8526340431634897])
FLANGE_WRIST=np.array([[.9983863753103657,-.005153609768199605,.05655162155930411],
                       [.008285980469295358,.998435639610392,-.055295714874210165],
                       [-.056178181906253316,.05567507397520554,.9968672419211915]])
FLANGE_OFFSET=np.array([.008427884508189952,.001262757503282772,.007676035597920062])

def placement_rotation(family):
    # The long hatch strip rests on its broad edge with its length into the pocket.
    roll=np.array([[1.,0.,0.],[0.,0.,1.],[0.,-1.,0.]])
    return roll @ rz(-np.pi/2) if family=='upper_hatch_finisher' else roll

class PocketAudit(PassageAudit):
    def geometry(self,sim,station):
        points,rot=super().geometry(sim,station)
        return local(station,points),rz(-YAW[station])@rot

class CompactJob(BatchJob):
    def __init__(self,orders=None,seed=0,use_navigation=True,count=None,stock=None,units_per_family=5,
                 grip_fixture='plain',arm_body_contact=True,calibrated_grasp=True,fixture_set='order'):
        if grip_fixture!='plain':raise ValueError('Compact rack uses the plain grasp feature.')
        sequence=tuple(zip(SEQUENCE,TARGETS)) if orders is None else orders
        if fixture_set not in ('order','shipment','pilot'):
            raise ValueError('Choose order, shipment or pilot pocket inserts.')
        self.fixture_set=fixture_set
        self.calibrated_grasp=calibrated_grasp
        self.target_frame_yaw_world=YAW['target']
        from .physics_flange import FlangeServo
        self.flange_servo=FlangeServo()
        self.place_rotation=placement_rotation(None)
        super().__init__(orders=sequence,seed=seed,use_navigation=False,count=count,
                         stock=stock,units_per_family=5,grip_fixture=grip_fixture,arm_body_contact=arm_body_contact)
        self.order_timeout=145.
        self._place_goal()
        if not use_navigation:
            raise ValueError('Compact orders require the camera and the surveyed rack map.')
        self.nav=CompactNavigator(self)
        self.batch_nav=True
        self.source_centers=(0.,);self.target_centers=(1.7,)
        self.stock_shelves={}
        for side,station in enumerate(('source','target')):
            for i in range(15):
                prefix=slot_name(station,i)
                for g in range(self.model.ngeom):
                    name=self.model.geom(g).name
                    if name==prefix+'_shelf' or name.startswith((prefix+'_saddle',prefix+'_dunnage',prefix+'_shelf_wing_')):
                        self.stock_shelves[g]=(side,i)
        self._set_supports()
    def _set_supports(self):
        target=self.orders[self.order_index]['target']
        self.target_support_geoms={g for g,where in self.stock_shelves.items() if where==(1,target)}
    def _set_profile(self):
        super()._set_profile()
        self.target_dock_lateral=.215
        if self.part_type=='back_door_finisher':
            from .physics import HAND_ANGLES
            self.grasp_family='air_duct'
            self.hand_shut=np.array(list(HAND_ANGLES.values()))
            self._normal_grip=self.hand_shut.copy()

        if self.calibrated_grasp and self.part_type in ('back_door_finisher','upper_hatch_finisher'):
            self.grasp_family='calibrated_flange'
            self.hand_shut=FLANGE_FINGERS.copy()
            self._normal_grip=self.hand_shut.copy()

    def _aim_flange(self,center,rotation):
        self.pick=center+rotation@FLANGE_OFFSET
        self.rot=rotation@FLANGE_WRIST

    def _goto(self,phase):
        if phase=='reach_pre' and self.grasp_family=='calibrated_flange':
            rotation=self.rot.copy()
            self._aim_flange(self.pick-rotation@np.array([.023,-.008,0.]),rotation)
        super()._goto(phase)

    def _acquire_retry_pose(self,ob):
        if self.grasp_family=='calibrated_flange':
            self._aim_flange(np.array(ob['xyz']),rz(ob['yaw']))
        else:
            super()._acquire_retry_pose(ob)

    def _inspect_held(self):
        pose=super()._inspect_held()
        if pose is not None:return pose
        from .physics_flange import read_pose
        tcp=self.data.site('grasp_center')
        return read_pose(self.model,self.data,self.part_type,tcp.xpos,tcp.xmat.reshape(3,3),
                         (-.12,-.068,-.052))

    def _make_scene(self,seed,grip_fixture,arm_body_contact):
        if self.fixture_set=='order':
            self.pocket_part_types={o['target']:o['family'] for o in self.orders}
        else:
            # A fixed cart keeps the same removable inserts for every queue size.
            # The pilot cart equips the three centre demonstration cells and uses
            # the standard web guides in the remaining twelve cells.
            count=3 if self.fixture_set=='pilot' else 15
            self.pocket_part_types={dst:self.stock[src] for src,dst in zip(SEQUENCE[:count],TARGETS[:count])}
        return scene(self.stock,seed,arm_body_contact,recipe=self.pocket_part_types)
    def _layout(self,o):
        s,t=o['source'],o['target']
        return o['unit'],slot_name('source',s),slot_name('target',t),cell('source',s)[1],cell('target',t)[1],cell('source',s)[2],cell('target',t)[2]
    def _target_rotation(self,family,slot):
        return placement_rotation(family)

    def _place_goal(self):
        # The part is rolled edge-on for the upright pocket. Determine the
        # height at which its actual colliding envelope rests on the pocket floor.
        self.place_rotation=self._target_rotation(self.part_type,self.orders[self.order_index]['target'])
        m=self.model;ids=np.array(sorted(self.part_geoms))
        edges=[]
        import mujoco
        from mujoco import mjtGeom
        for g in ids:
            if not m.geom_contype[g]:continue
            # Use the fixed local collision shape to calculate the lowest edge.
            rot=np.empty(9);mujoco.mju_quat2Mat(rot,m.geom_quat[g])
            orient=self.place_rotation @ rot.reshape(3,3)
            radius=m.geom_size[g,0] if m.geom_type[g]==mjtGeom.mjGEOM_SPHERE else np.abs(orient[2])@m.geom_size[g]
            edges.append((self.place_rotation @ m.geom_pos[g])[2]-radius)
        self.dest=cell('target',self.orders[self.order_index]['target'])
        self.dest[2]-=min(edges)
        if self.part_type=='upper_hatch_finisher':
            self.dest[0]+=.036
        self.target_world=world('target',self.dest)
    def _snapshot_order(self):
        r=super()._snapshot_order()
        wrist=self.flange_servo
        r['wrist_depth_observations']=dict(fixes=wrist.fixes,last_fix_s=wrist.last_fix,
            last_orientation_error_deg=wrist.error,feedback_enabled=bool(getattr(self,'flange_visual_servo',False)))
        return r

    def _select(self):
        from .physics_flange import FlangeServo
        self.flange_servo=FlangeServo()
        super()._select();self._place_goal();self._set_supports()
    def _passage(self):
        o=self.orders[self.order_index]
        def mouth(station):
            _,y,z=cell(station,o[station])
            return Opening(MOUTH_X,y,PITCH[station]-.008,z+.001,z+HEIGHT[station]-.010)
        return PocketAudit(self,mouth('source'),mouth('target'),self.part_name,self.target_rack+'_shelf')
    def inventory(self):
        source=[None]*15;dest=[None]*15;parts=[];supported={}
        m,d=self.model,self.data
        for c in d.contact[:d.ncon]:
            a,b=map(int,c.geom)
            if a in self.stock_shelves and c.frame[2]>.17:supported[int(m.geom_bodyid[b])]=self.stock_shelves[a]
            if b in self.stock_shelves and c.frame[2]<-.17:supported[int(m.geom_bodyid[a])]=self.stock_shelves[b]
        for i,(unit,bid) in enumerate(self.body_ids.items()):
            location=supported.get(bid);confirmed=location is not None
            if not confirmed and d.time<.060 and np.linalg.norm(d.xpos[bid]-self.spawn_poses[unit])<.005:location=(0,i)
            station=None;slot=None
            if location is not None:
                side,idx=location;side_name=('source','target')[side]
                pos=local(side_name,d.xpos[bid]);nom=cell(side_name,idx)
                if abs(pos[1]-nom[1])<=PITCH[side_name]/2 and -.06<pos[0]-RACK_X<.21:
                    (source,dest)[side][idx]=unit
                    station=side_name;slot=idx
            parts.append(dict(unit=unit,family=self.stock[i],station=station,cell=slot,support_confirmed=confirmed,xyz_m=d.xpos[bid].tolist()))
        return dict(source=source,target=dest,parts=parts)
    def summary(self):
        r=super().summary()
        final_checks=[]
        for order in self.orders:
            expected=rz(YAW['target']) @ self._target_rotation(order['family'],order['target'])
            idx=order['target'];unit=order['unit']
            if r['inventory']['target'][idx]!=unit:
                continue
            pose=self.data.xmat[self.body_ids[unit]].reshape(3,3)
            rotation_error=float(np.rad2deg(np.arccos(np.clip((np.trace(expected.T@pose)-1.)/2,-1,1))))
            supported=[p['unit'] for p in r['inventory']['parts']
                       if p['station']=='target' and p['cell']==idx and p['support_confirmed']]
            final_checks.append(dict(unit=unit,cell=idx,orientation_error_deg=round(rotation_error,3),
                                     edge_tilt_deg=round(float(np.rad2deg(np.arcsin(np.clip(abs(pose[2,2]),0,1)))),3),
                                     sole_occupant=supported==[unit],upright=bool(rotation_error<=20. and abs(pose[2,2])<=np.sin(np.deg2rad(15.)))))
        verified=sum(q['upright'] and q['sole_occupant'] for q in final_checks)
        r.update(layout='compact perpendicular racks',source_grid=[ROWS,COLS],destination_grid=[ROWS,COLS],
                 rack_angle_deg=90,commanded_part_roll_deg=-90,hatch_pre_roll_yaw_deg=-90,manipulation_hand='right',
                 end_board_fixes=getattr(self.nav,'end_board_fixes',0),optical_relocalizations=getattr(self.nav,'relocalizations',0),
                 receiving_fixture_set=self.fixture_set,
                 receiving_fixture_inserts={slot_name('target',k):v for k,v in self.pocket_part_types.items()},
                 grasp_strategy='calibrated three-finger flange' if self.calibrated_grasp else 'baseline grip',
                 final_pocket_checks=final_checks,verified_upright_targets=verified)
        r['success']=bool(r['success'] and verified==len(self.orders) and sum(r['hand_stock_contact_audit']['left_by_unit'])==0)
        return r
