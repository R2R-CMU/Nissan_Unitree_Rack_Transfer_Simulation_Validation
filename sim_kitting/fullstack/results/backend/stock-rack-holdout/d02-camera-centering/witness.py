"""Repeat one matched branch with independent raw physical scoring and recorded camera pixels."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import cv2
import mujoco
import numpy as np
import compare
from sim_kitting.fullstack import factory_cycle

class PhysicalWitness:
    def __init__(self,root):
        self.root=root
        (root/'head').mkdir(parents=True,exist_ok=True)
        self.rows=[]; self.frames=[]

    def wrap_engine(self,j):
        engine=factory_cycle.factory_engine(j)
        original=engine.control_cycle
        m=j.model;body=m.body('part_02').id
        world=mujoco.MjData(m)
        def step(job):
            result=original(job)
            # Scoring-only MuJoCo data. Never pass these measurements to the controller.
            d=job.data;world.qpos[:]=d.qpos
            mujoco.mj_kinematics(m,world);mujoco.mj_comPos(m,world);mujoco.mj_collision(m,world)
            touching=set()
            for c in world.contact[:world.ncon]:
                if c.dist>=0:continue
                for a,b in (c.geom,c.geom[::-1]):
                    if m.geom_bodyid[a]==body:
                        name=m.geom(b).name
                        link=m.body(m.geom_bodyid[b]).name
                        if link.startswith('right_hand_'):touching.add(link.split('_')[2])
                        elif name:touching.add(name)
            self.rows.append(dict(t=float(d.time),part_xyz=world.xpos[body].tolist(),contacts=sorted(touching),
                phase=job.policy.phase,part_speed_m_s=float(np.linalg.norm(d.qvel[int(m.joint('part_02_free').dofadr.item()):][:3]))))
            return result
        engine.control_cycle=step
        return engine

    def wrap_read(self,original):
        def observe(guard,frame):
            result=original(guard,frame)
            if guard.active:
                name=f'{len(self.frames):04d}.png'
                cv2.imwrite(str(self.root/'head'/name),cv2.cvtColor(frame.rgb,cv2.COLOR_RGB2BGR))
                self.frames.append(dict(t=frame.timestamp,file=name,sha256=hashlib.sha256((self.root/'head'/name).read_bytes()).hexdigest()))
            return result
        return observe

if __name__=='__main__':
    root=Path(sys.argv[1]);root.mkdir(exist_ok=True)
    w=PhysicalWitness(root)
    compare.factory_engine=w.wrap_engine
    compare.CameraReturn.observe=w.wrap_read(compare.CameraReturn.observe)
    compare.run(170171903,2,root)
    (root/'contacts.json').write_text(json.dumps(w.rows,indent=2))
    (root/'frames.json').write_text(json.dumps(w.frames,indent=2))
