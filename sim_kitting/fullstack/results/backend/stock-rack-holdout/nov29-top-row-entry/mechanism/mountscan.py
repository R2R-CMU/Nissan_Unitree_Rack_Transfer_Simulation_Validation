"""Offline evaluation of candidate fixed-camera mounts on the destination rack. For seated parts from recorded runs
(final plant state, robot back in the aisle) render each candidate camera and run the controller's own part locator
on that frame; compare with the plant truth. Diagnostic only."""
import sys,json,math,glob,os
import xml.etree.ElementTree as ET
import numpy as np, mujoco, cv2
from sim_kitting.fullstack.onboard_score import target_point
from sim_kitting.fullstack.compact_cell import YAW, cell, world
from sim_kitting.fullstack.physics import rz
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.onboard_vision import OnboardVision, CameraFrame, sensor_scene_options
from sim_kitting.physics.industrial_cell import MOUTH_X
register_nissan_parts(); A=rz(YAW['target'])
def ang(A_,B): return math.degrees(math.acos(np.clip((np.trace(A_.T@B)-1)/2,-1,1)))
RUNS='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
W,Hh,FOV=1280,720,58.
# name: (mount offset from pocket shelf point [x into rack, y lateral, z up], aim offset)
MOUNTS={
 'rear-ceil-centre':([.250,.0,.222],[.03,.0,.04]),
 'rear-ceil-plus':([.250,.085,.222],[.03,.0,.04]),
 'rear-ceil-minus':([.250,-.085,.222],[.03,.0,.04]),
 'rear-mid-plus':([.262,.085,.14],[.05,.0,.05]),
 'rear-mid-minus':([.262,-.085,.14],[.05,.0,.05]),
 'rear-mid-centre':([.262,.0,.15],[.05,.0,.05]),
 'rear-low-plus':([.262,.085,.07],[.06,.0,.05]),
 'rear-low-minus':([.262,-.085,.07],[.06,.0,.05]),
}
def add(xml,slot):
    root=ET.fromstring(xml); wb=root.find('worldbody'); poses={}
    pocket=cell('target',slot)
    for name,(m,a) in MOUNTS.items():
        eye=pocket+np.array(m); aim=pocket+np.array(a); f=(aim-eye)/np.linalg.norm(aim-eye)
        up0=np.array([0,0,1.]) if abs(f[2])<.95 else np.array([1.,0,0])
        r=np.cross(f,up0); r/=np.linalg.norm(r); u=np.cross(r,f); R=A@np.column_stack((r,u,-f)); e=world('target',eye)
        ET.SubElement(wb,'camera',name='scan_'+name,mode='fixed',pos=' '.join(f'{v:.6f}' for v in e),xyaxes=' '.join(f'{v:.6f}' for v in np.r_[R[:,0],R[:,1]]),fovy=str(FOV))
        poses[name]=(e,R)
    g=root.find('visual/global') if root.find('visual') is not None else None
    if g is None:
        v=root.find('visual') or ET.SubElement(root,'visual'); g=ET.SubElement(v,'global')
    g.set('offwidth',str(W)); g.set('offheight',str(Hh))
    return ET.tostring(root,encoding='unicode'),poses
vision=OnboardVision()
for f in sys.argv[1:]:
    f=RUNS+f; s=json.load(open(f+'/onboard-score.json')); o=s['by_order'][0]; slot=o['destination']-1
    xml,poses=add(open(f+'/scene.xml').read(),slot)
    cwd=os.getcwd(); os.chdir(f); m=mujoco.MjModel.from_xml_string(xml); os.chdir(cwd)
    d=mujoco.MjData(m); tr=np.load(f+'/trajectory.npz',allow_pickle=True); d.qpos[:]=tr['qpos'][-1]; mujoco.mj_forward(m,d)
    body=m.body(str(tr['active_part'][0])).id; seat,R=target_point(m,body,slot,o['family'])
    truth=(d.xpos[body].copy(),d.xmat[body].reshape(3,3).copy())
    print('==',o['family'],'D%02d'%(slot+1),'true offset from seat %.0f mm %.0f°'%(1000*np.linalg.norm(truth[0]-seat),ang(R,truth[1])))
    ren=mujoco.Renderer(m,Hh,W)
    for name,(e,Rc) in poses.items():
        ren.update_scene(d,camera='scan_'+name,scene_option=sensor_scene_options()); rgb=ren.render().copy(); ren.enable_depth_rendering(); z=ren.render().copy(); ren.disable_depth_rendering()
        depth=np.where((z>.05)&(z<.9),np.rint(1000*z)*.001,np.nan).astype(np.float32)
        cv2.imwrite(f"mount/{o['family'][:5]}-D{slot+1:02d}-{name}.jpg",cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
        frame=CameraFrame(rgb,depth,FOV,'scan_'+name,float(d.time))
        out=[]
        for unit in (o.get('serial') or o.get('unit'),None):
            try: pose=vision.locate_part(frame,e,Rc,o['family'],seat,R,unit=unit)
            except Exception as ex: pose=None; out.append('error '+type(ex).__name__+' '+str(ex)[:60]); continue
            out.append('none' if pose is None else '%s: %.1f mm %.1f°'%(vision.last_part_method,1000*np.linalg.norm(pose[0]-truth[0]),ang(pose[1],truth[1])))
        print('   %-22s with serial -> %s | marks only -> %s'%(name,out[0],out[1]))
