"""Measure the free workpiece crossing front rack openings using MuJoCo geometry."""
from __future__ import annotations

import numpy as np
from itertools import product

SIGNS=np.array(list(product((-1.,1.),repeat=3)))
EDGES=np.array([(i,i^bit) for i in range(8) for bit in (1,2,4) if i<(i^bit)])


class Opening:
    axis=0
    edge_labels=("left","right","lip","roof")
    def __init__(self, front_x, center_y, width, bottom_z, top_z):
        self.front_x=float(front_x)
        self.plane=self.front_x
        self.left=float(center_y-width/2)
        self.right=float(center_y+width/2)
        self.bottom=float(bottom_z)
        self.top=float(top_z)

    def margins(self, low, high):
        return np.array([low[1]-self.left,self.right-high[1],low[2]-self.bottom,self.top-high[2]])

    @classmethod
    def from_site(cls, sim, rack, slot):
        name=f"{rack}_mouth{slot}"
        x,y,z=sim.data.site(name).xpos
        half_depth,half_width,half_height=sim.model.site(name).size
        if rack=="source" and sim.workcell=="open_tote":
            return TopOpening(x,y,z,half_depth,half_width)
        return cls(x,y,2*half_width,z-half_height,z+half_height)

    def initially_inside(self,lo,hi):
        return bool(lo[0]>=self.front_x-.002)

    def outside(self,lo,hi):
        return bool(hi[0]<self.front_x)


class TopOpening:
    axis=2
    edge_labels=("front","back","left","right")
    def __init__(self,x,y,z,half_depth,half_width):
        self.plane=float(z)
        self.front_x=float(x-half_depth)
        self.back=float(x+half_depth)
        self.left=float(y-half_width)
        self.right=float(y+half_width)

    def margins(self,lo,hi):
        return np.array([lo[0]-self.front_x,self.back-hi[0],lo[1]-self.left,self.right-hi[1]])

    def initially_inside(self,lo,hi):
        return bool(hi[2]<=self.plane+.002 and min(self.margins(lo,hi))>=-.002)

    def outside(self,lo,hi):
        return bool(lo[2]>=self.plane)


class PassageAudit:
    def __init__(self, sim, source, target, part_name="part", target_shelf="target_shelf"):
        self.part_name=part_name
        self.target_shelf=target_shelf
        self.source=source
        self.target=target
        part=sim.model.body(self.part_name).id
        self.geoms=np.flatnonzero((sim.model.geom_bodyid==part)&(sim.model.geom_contype!=0))
        self.half=np.asarray(sim.model.geom_size)[self.geoms,:3].copy()
        self.local_corners=SIGNS[None,:,:]*self.half[:,None,:]
        self.z0=float(sim.data.body(self.part_name).xpos[2])
        self.source_exited_at=None
        self.source_initially_inside=None
        self.target_entered_at=None
        self.target_release=None
        self.source_cross_samples=0
        self.target_cross_samples=0
        self.max_preexit_lift=0.
        self.minimum_source_margin=None
        self.minimum_target_margin=None
        self.source_edges=self.target_edges=None
        self.front_wall_margin=None
        self.front_wall_samples=0
        self.exited_bin=False
        if source.axis==2:
            wall=sim.data.geom("source_front_wall").xpos
            half=sim.model.geom("source_front_wall").size
            self.wall_y=(float(wall[1]-half[1]),float(wall[1]+half[1]))
        self.panel_contacts=set()
        self.settled_panel_contacts=set()
        self.sample(sim)

    def geometry(self, sim, station):
        return sim.data.geom_xpos[self.geoms],sim.data.geom_xmat[self.geoms].reshape((-1,3,3))

    def bounds(self, sim, station='source'):
        points,rotation=self.geometry(sim,station)
        # Every active proxy collision geom is a box, including its end profiles.
        extent=(np.abs(rotation)*self.half[:,None,:]).sum(axis=2)
        return (points-extent).min(axis=0), (points+extent).max(axis=0)

    def section(self,sim,x,axis=0,station="source"):
        """Clip every oriented box to the opening plane; a tilted part can fit."""
        centers,rotation=self.geometry(sim,station)
        vertices=self.local_corners @ rotation.transpose(0,2,1)+centers[:,None,:]
        ends=vertices[:,EDGES,:]
        a,b=ends[:,:,0,:],ends[:,:,1,:]
        dx=b[:,:,axis]-a[:,:,axis]
        crosses=((a[:,:,axis]-x)*(b[:,:,axis]-x)<=0)&(np.abs(dx)>1e-10)
        if not crosses.any():return None
        a,b=a[crosses],b[crosses]
        mix=(x-a[:,axis])/(b[:,axis]-a[:,axis])
        points=a+mix[:,None]*(b-a)
        return points.min(axis=0),points.max(axis=0)

    def sample(self, sim, contacts=()):
        lo,hi=self.bounds(sim)
        t=float(sim.sim_time)
        z=float(sim.data.body(self.part_name).xpos[2])
        panels=(self.panel_contacts if self.target_release is None else self.settled_panel_contacts)
        panels.update(n for n in contacts if "_roof" in n or "_divider" in n or
                      (n.startswith("source_") and n.endswith(("_front","_back","_front_wall","_back_wall"))))
        if self.source_initially_inside is None:
            self.source_initially_inside=self.source.initially_inside(lo,hi)
        if self.source_exited_at is None:
            a=self.source.axis
            if self.source.outside(lo,hi):
                self.source_exited_at=t
            elif lo[a] <= self.source.plane <= hi[a]:
                section=self.section(sim,self.source.plane,a)
                if section is not None:
                    margins=self.source.margins(*section)
                    self.source_edges=margins if self.source_edges is None else np.minimum(self.source_edges,margins)
                    d=float(min(margins))
                    self.minimum_source_margin=d if self.minimum_source_margin is None else min(d,self.minimum_source_margin)
                    self.source_cross_samples+=1
            self.max_preexit_lift=max(self.max_preexit_lift,z-self.z0)
        if self.source.axis==2 and not self.exited_bin:
            in_station=hi[1]>=self.wall_y[0] and lo[1]<=self.wall_y[1]
            if in_station and lo[0]<=self.source.front_x<=hi[0]:
                cut=self.section(sim,self.source.front_x)
                if cut is not None:
                    clearance=float(cut[0][2]-self.source.plane)
                    self.front_wall_samples+=1
                    self.front_wall_margin=clearance if self.front_wall_margin is None else min(clearance,self.front_wall_margin)
            self.exited_bin=bool(hi[0]<self.source.front_x or not in_station)
        if self.source_exited_at is None:
            return
        # Evaluate only passages at the requested slot, not any neighboring opening.
        lo,hi=self.bounds(sim,'target')
        overlaps_slot = hi[1]>=self.target.left and lo[1]<=self.target.right
        if overlaps_slot and lo[0] <= self.target.front_x <= hi[0]:
            section=self.section(sim,self.target.front_x,station="target")
            if section is not None:
                margins=self.target.margins(*section)
                self.target_edges=margins if self.target_edges is None else np.minimum(self.target_edges,margins)
                d=float(min(margins))
                self.minimum_target_margin=d if self.minimum_target_margin is None else min(d,self.minimum_target_margin)
                self.target_cross_samples+=1
        if overlaps_slot and lo[0]>=self.target.front_x-.002 and self.target_cross_samples:
            if self.target_entered_at is None:
                self.target_entered_at=t

    def release(self, sim):
        lo,hi=self.bounds(sim,"target")
        shelf=sim.data.geom(self.target_shelf).xpos[2]+sim.model.geom(self.target_shelf).size[2]
        self.target_release={"sim_s":float(sim.sim_time),
                             "fully_inside":bool(lo[0]>=self.target.front_x-.002 and
                                              lo[1]>=self.target.left-.002 and hi[1]<=self.target.right+.002 and
                                              lo[2]>=shelf-.002 and hi[2]<=self.target.top+.002),
                             "front_depth_mm":float(lo[0]-self.target.front_x)*1000}

    def result(self):
        source_margin=self.minimum_source_margin
        target_margin=self.minimum_target_margin
        source_order=(self.front_wall_samples>0 and self.front_wall_margin is not None and
                      self.front_wall_margin>=-.002 and self.exited_bin) if self.source.axis==2 else self.max_preexit_lift<=.05
        clean = (self.source_initially_inside and self.source_cross_samples>0 and self.source_exited_at is not None
                 and source_margin is not None and source_margin>=-.002
                 and self.target_cross_samples>0 and self.target_entered_at is not None
                 and target_margin is not None and target_margin>=-.002 and self.target_release is not None
                 and self.target_release["fully_inside"] and self.target_entered_at<=self.target_release["sim_s"]+.021
                 and source_order and not self.panel_contacts)
        return {"source_initially_inside":self.source_initially_inside,
                "source_access":"top" if self.source.axis==2 else "front",
                "tote_front_wall_samples":self.front_wall_samples,
                "minimum_above_tote_front_mm":self.front_wall_margin*1000 if self.front_wall_margin is not None else None,
                "source_cross_samples":self.source_cross_samples,"source_exit_s":self.source_exited_at,
                "max_center_rise_before_exit_mm":self.max_preexit_lift*1000,
                "source_min_edge_clearance_mm":None if source_margin is None else source_margin*1000,
                "target_cross_samples":self.target_cross_samples,"target_entry_s":self.target_entered_at,
                "target_min_edge_clearance_mm":None if target_margin is None else target_margin*1000,
                "minimum_edge_mm_per_side":{name:dict(zip(labels,(1000*value).tolist()))
                                            for name,value,labels in [("source",self.source_edges,self.source.edge_labels),("target",self.target_edges,self.target.edge_labels)]
                                            if value is not None},
                "panel_contacts_before_release":sorted(self.panel_contacts),
                "panel_contacts_after_release":sorted(self.settled_panel_contacts),
                "release":self.target_release,"cleared_both_openings":bool(clean)}
