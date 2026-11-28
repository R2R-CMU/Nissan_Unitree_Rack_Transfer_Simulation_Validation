"""Navigate the open aisle and dock squarely to each rack's own face."""
import numpy as np

from .compact_cell import ORIGIN,YAW,cell,world,local,fiducials
from .navigation import DockNavigator,RackMap,CORNERS,wrap,yaw_rotation,detect_pose
import math

class CompactRackMap(RackMap):
    """Use the same sampled occupancy test without constructing an array per sample."""
    def __init__(self):
        super().__init__()
        self.origin=np.array([-1.5,-1.5])
        self.shape=(63,90)
        self.boxes=[(.273,-.80,.65,.80),(-.71,1.973,.47,2.35)]
        self.x_min,self.y_min=self.origin
        self.x_max,self.y_max=self.origin+(np.asarray(self.shape)-1)*self.resolution+1e-8
        self.radius_sq=self.radius**2

    def _clear(self,x,y):
        if not (self.x_min<=x<=self.x_max and self.y_min<=y<=self.y_max):return False
        for left,bottom,right,top in self.boxes:
            dx=max(left-x,0.,x-right)
            dy=max(bottom-y,0.,y-top)
            if dx*dx+dy*dy<self.radius_sq:return False
        return True

    def free(self,point):
        return self._clear(float(point[0]),float(point[1]))

    def visible(self,a,b):
        x,y=map(float,a);end_x,end_y=map(float,b)
        if not self._clear(x,y) or not self._clear(end_x,end_y):return False
        dx=end_x-x;dy=end_y-y
        steps=1+int(math.hypot(dx,dy)/.02)
        for i in range(1,steps):
            t=i/steps
            if not self._clear(x+t*dx,y+t*dy):return False
        return True


class CompactNavigator(DockNavigator):
    def __init__(self,job,camera=True):
        super().__init__(job.model,job.data,camera=camera,initial_pose=job.data.qpos[:2].tolist()+[0.])
        self.job=job
        self.source_centers=(0.,)
        self.target_centers=(ORIGIN['target'][1],)
        self.map=CompactRackMap()
        self.surveyed_tags={tag:c+CORNERS @ yaw_rotation(YAW[station]).T*(2 if tag==30 else 1) for tag,(station,c) in fiducials().items()}
        self.end_board_tags={}
        self.end_board_fixes=0
        if any(self.m.geom(g).name=='dock_tag_214' for g in range(self.m.ngeom)):
            station,center=fiducials(end_board=True)[214]
            self.end_board_tags={214:center+CORNERS @ yaw_rotation(YAW[station]).T}
        self.control_pose=self.pose.copy()
        self.control_yaw_world=0.
        self.active_station='source'
        self.escaping=False
        self.escape_count=0
        self.no_route=False
        self.pending_fix=None
        self.relocalizations=0
    def _fix_weight(self,err):
        normal=super()._fix_weight(err)
        now=float(self.d.time)
        if normal or now-self.last_fix<.7 or abs(err[2])>=.25 or np.linalg.norm(err[:2])>.85:
            self.pending_fix=None
            return normal
        # Slipping feet can bias odometry beyond the normal update gate. Two
        # recent optical fixes must agree on the correction before replanning.
        previous=self.pending_fix
        self.pending_fix=(now,err[:2].copy())
        if previous is None or now-previous[0]>.36 or np.linalg.norm(previous[1]-err[:2])>.06:
            return 0.
        self.pending_fix=None
        self.route=[]
        self.job.velocity_integral[:]=0
        self.relocalizations+=1
        return 1.
    def _visual_fix(self,imu):
        pose,ids=super()._visual_fix(imu)
        plausible=pose is not None and (not self.valid or (
            np.linalg.norm(pose[:2]-self.pose[:2])<.38 and abs(wrap(pose[2]-self.pose[2]))<.55))
        if plausible or not self.end_board_tags:return pose,ids
        order=self.job.orders[self.job.order_index]
        if order['target']%5!=4 or self.job.phase in ('walk_to_source','reach_pre','enter','reach','close','lift','extract'):
            return pose,ids
        alternate,seen=detect_pose(self.frame,self.detector,imu,self.end_board_tags,self.detected)
        if alternate is not None and (not self.valid or (
              np.linalg.norm(alternate[:2]-self.pose[:2])<.38 and abs(wrap(alternate[2]-self.pose[2]))<.55)):
            self.end_board_fixes+=1
            return alternate,seen
        return pose,ids

    def select_banks(self,*_):
        self.target_key=None
        self.route=[]
    def command(self,station,slot=0,goal_offset_x=0.):
        self.observe()
        if station=='destination':station='target'
        order=self.job.orders[self.job.order_index]
        active=order[station]
        self.control_yaw_world=YAW[station]
        base=local(station,[*self.pose[:2],0.])
        self.control_pose=np.r_[base[:2],wrap(self.pose[2]-self.control_yaw_world)]
        _,y,_=cell(station,active)
        if station=='target':goal_offset_x+=getattr(self.job,'target_dock_advance',0.)
        lateral=getattr(self.job,'target_dock_lateral',.145) if station=='target' else .145
        goal=world(station,[.025+goal_offset_x,y+lateral,0.])[:2]
        self.at_goal=False
        key=(station,active,round(float(goal_offset_x),4))
        if self.lost:return np.zeros(3)
        position=self.pose[:2]
        self.no_route=False
        if not self.map.free(position):
            # A loaded walking step can cross the planner's inflated margin
            # while the robot is still physically outside a rack. Move along
            # the outward surface normal until grid planning can start again.
            closest_vector=None;distance=float('inf')
            for xmin,ymin,xmax,ymax in self.map.boxes:
                nearest=np.clip(position,[xmin,ymin],[xmax,ymax])
                delta=position-nearest;d=np.linalg.norm(delta)
                if d<distance:
                    distance=d
                    if d>.001:closest_vector=delta/d
                    else:
                        sides=[(position[0]-xmin,[-1.,0]),(xmax-position[0],[1.,0]),(position[1]-ymin,[0,-1.]),(ymax-position[1],[0,1.])]
                        closest_vector=np.array(min(sides,key=lambda pair:pair[0])[1])
            if distance<self.map.radius and closest_vector is not None:
                if not self.escaping:self.escape_count+=1
                self.escaping=True;self.route=[];self.job.velocity_integral[:]=0
                speed=yaw_rotation(self.pose[2])[:2,:2].T@(closest_vector*.19)
                return np.r_[speed,0.]
            self.no_route=True;self.job.velocity_integral[:]=0;return np.zeros(3)
        self.escaping=False
        if key!=self.target_key or not self.route:
            self.target_key=key
            self.route=[]
            anchor=self.pose[:2].copy()
            # Leave the cart mouth before traversing the shared aisle. Approach
            # the selected cell along the outward normal of its own rack face.
            stops=[]
            if self.active_station!=station:
                prev=self.active_station
                here=local(prev,[*anchor,0.]);here[0]=min(here[0],-.29)
                stops.append(world(prev,here)[:2])
            if self.active_station!=station or (station=='target' and anchor[1]<.94) or (station=='source' and anchor[1]>1.2):
                # Cross the corner behind the supply rack's outer front post.
                stops.append(np.array([-.36,1.10]))
            if np.linalg.norm(goal-anchor)>.52:
                stops.append(world(station,[-.30,y+lateral,0.])[:2])
            stops.append(goal)
            self.active_station=station
            for point in stops:
                leg=self.map.plan(anchor,point)
                if not leg:
                    self.route=[];self.no_route=True;self.job.velocity_integral[:]=0;return np.zeros(3)
                self.route.extend(leg);anchor=point
        while len(self.route)>1 and np.linalg.norm(self.route[0]-self.pose[:2])<.075:
            self.route.pop(0)
        if not self.route or not self.map.visible(self.pose[:2],self.route[0]):
            self.route=[];self.no_route=True;self.job.velocity_integral[:]=0;return np.zeros(3)
        err=self.route[0]-self.pose[:2]
        heading_error=wrap(YAW[station]-self.pose[2])
        body=yaw_rotation(self.pose[2])[:2,:2].T @ err
        fresh=self.renderer is None or self.d.time-self.last_fix<.65 or goal_offset_x<-.10
        self.at_goal=bool(len(self.route)==1 and np.linalg.norm(err)<.044 and abs(heading_error)<.13 and fresh)
        return np.r_[np.clip(1.55*body,[-.24,-.29],[.24,.29]),np.clip(1.1*heading_error,-.32,.32)]
