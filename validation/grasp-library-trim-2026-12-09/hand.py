"""Standalone Dex3 right hand from a recorded adopted-controller scene (stock-posture3-gh): the right_wrist_yaw_link
subtree (meshes, finger joints, damping, armature, torque limits, fingertip pads, the scene's collision masks: no hand
self-contact). The wrist yaw hinge is removed; the wrist is a free body (0.05 kg m2 reflected arm inertia) welded to a
mocap target, i.e. a stiff arm. Friction is set here: pads `pad_friction` with torsional 0.005 m, links `link_friction`. Finger PD gains and the closed posture are the pipeline's
(physics.HAND_ANGLES; kp 6.72, kd 0.0658 from robot-bus)."""
import copy, xml.etree.ElementTree as ET
import numpy as np
SCENE='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-1373938591-head-wrist-rgbd-shipment-r2/scene.xml'
FINGERS=['thumb_0','thumb_1','thumb_2','index_0','index_1','middle_0','middle_1']
SHUT=np.array([0.,-1.00,-1.25,.99,1.,.99,1.])
KP,KD=6.72,.0658
GRASP_SITE=[0.147,0.055,0.0]

def hand_xml(part_xml='', pad_friction=1.0, extra_assets='', timestep=.002, link_friction=.5):
    root=ET.parse(SCENE).getroot()
    meshdir=root.find('compiler').get('meshdir')
    wrist=copy.deepcopy(root.find(".//body[@name='right_wrist_yaw_link']"))
    wrist.set('pos','0 0 0')
    for j in wrist.findall('joint'): wrist.remove(j)   # the wrist yaw hinge belongs to the arm; the weld is the arm here
    if wrist.get('quat'): wrist.attrib.pop('quat')
    needed={g.get('mesh') for g in wrist.iter('geom') if g.get('mesh')}
    meshes=''.join(ET.tostring(m,encoding='unicode') for m in root.find('asset').findall('mesh') if m.get('name') in needed)
    for g in wrist.iter('geom'):
        # priority 1: the hand's own friction applies (MuJoCo otherwise takes the larger of the two geoms')
        if g.get('name','').startswith('pad_'): g.set('friction',f'{pad_friction} .005 .0001'); g.set('priority','1')
        elif g.get('contype') not in (None,'0'): g.set('friction',f'{link_friction} .005 .0001'); g.set('priority','1')
        # scene masks kept: links 144/106, pads 129/106 -> no self-contact; parts and tables use 2/11
    if wrist.find(".//site[@name='grasp_center']") is None: ET.SubElement(wrist,'site',name='grasp_center',pos=' '.join(map(str,GRASP_SITE)),size='.004')
    body=ET.Element('body',name='hand',pos='0 0 .5'); ET.SubElement(body,'freejoint',name='hand_free'); ET.SubElement(body,'inertial',pos='0 0 0',mass='.05',diaginertia='.05 .05 .05'); body.append(wrist)   # .05 kg m2: reflected arm inertia (a MuJoCo weld's stiffness scales with the body's inertia)
    acts=''.join(f'<motor name="{f}" joint="right_hand_{f}_joint"/>' for f in FINGERS)
    return f'''<mujoco model="dex3 grasp lab"><compiler angle="radian" meshdir="{meshdir}"/>
<option timestep="{timestep}" gravity="0 0 -9.81" integrator="implicitfast" solver="Newton" iterations="35" cone="elliptic"/>
<asset>{meshes}{extra_assets}</asset>
<worldbody><body name="target" mocap="true" pos="0 0 .5"/>{ET.tostring(body,encoding='unicode')}{part_xml}</worldbody>
<equality><weld name="arm" body1="target" body2="hand" solref="-20000 -283"/></equality>
<actuator>{acts}</actuator></mujoco>'''

class Hand:
    def __init__(self,m,d):
        import mujoco
        self.m,self.d=m,d
        self.q=np.array([m.jnt_qposadr[m.joint('right_hand_'+f+'_joint').id] for f in FINGERS])
        self.v=np.array([m.jnt_dofadr[m.joint('right_hand_'+f+'_joint').id] for f in FINGERS])
        self.a=np.array([m.actuator(f).id for f in FINGERS])
        self.lim=np.array([m.jnt_actfrcrange[m.joint('right_hand_'+f+'_joint').id][1] for f in FINGERS])
    def drive(self,closure,shut=SHUT):
        tau=KP*(closure*shut-self.d.qpos[self.q])-KD*self.d.qvel[self.v]
        self.d.ctrl[self.a]=np.clip(tau,-self.lim,self.lim)

if __name__=='__main__':
    import mujoco
    m=mujoco.MjModel.from_xml_string(hand_xml()); d=mujoco.MjData(m); h=Hand(m,d)
    print('bodies',m.nbody,'geoms',m.ngeom,'limits',h.lim)
    w=m.body('right_wrist_yaw_link').id
    for c in (0.,1.):
        d.qpos[h.q]=c*SHUT; mujoco.mj_kinematics(m,d)
        R=d.xmat[w].reshape(3,3); p=d.xpos[w]
        print('closure',c,{n:np.round(R.T@(d.geom_xpos[m.geom('pad_'+n).id]-p),3).tolist() for n in ('thumb','index','middle')},
              'site',np.round(R.T@(d.site_xpos[m.site('grasp_center').id]-p),3).tolist())
