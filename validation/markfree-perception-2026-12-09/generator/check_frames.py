"""Ground-truth check of the hand-made entries: replay the last close-phase frame of a pillar and a hatch order on the
recorded full-robot scene and express the grasp_center site and the wrist in the part body frame. Read-only."""
import sys, numpy as np, mujoco
# Constants copied verbatim from the pipeline (not imported: importing writes __pycache__ into the protected tree).
BLOCK_PICK=np.array([.023,-.008,0.])                       # part_library.BLOCK_PICK
FLANGE_OFFSET=np.array([.008427884508189952,.001262757503282772,.007676035597920062])   # compact_job
FLANGE_WRIST=np.array([[.9983863753103657,-.005153609768199605,.05655162155930411],
                       [.008285980469295358,.998435639610392,-.055295714874210165],
                       [-.056178181906253316,.05567507397520554,.9968672419211915]])
RUN='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-posture3-gh-1373938591-head-wrist-rgbd-shipment'
t=np.load(RUN+'/trajectory.npz', allow_pickle=True)
ph=t['phase']; ap=t['active_part']
m=mujoco.MjModel.from_xml_path(RUN+'/scene.xml'); d=mujoco.MjData(m)
site=m.site('grasp_center').id; wb=m.body('right_wrist_yaw_link').id
def pose_in_part(i, part):
    d.qpos[:]=t['qpos'][i]; mujoco.mj_forward(m,d)
    pb=m.body(part).id
    Rp=d.xmat[pb].reshape(3,3); pp=d.xpos[pb]
    ps=d.site_xpos[site]; Rw=d.xmat[wb].reshape(3,3)
    return Rp.T@(ps-pp), Rp.T@Rw
for part,fam in [('part_02','pillar'),('part_03','hatch'),('part_01','back door')]:
    idx=np.where((ph=='close')&(ap==part))[0]
    if len(idx)==0:
        print(part,'no close frames; unique active_part sample',list(dict.fromkeys(ap.tolist()))[:20]); continue
    off,Rwp=pose_in_part(idx[-1],part)
    print(f'== {part} ({fam}) frame {idx[-1]} t={t["time"][idx[-1]]:.2f}')
    print(' site in part frame   ', np.round(off*1000,1),'mm')
    print(' wrist R in part frame\n', np.round(Rwp,3))
print('BLOCK_PICK mm', BLOCK_PICK*1000)
print('FLANGE_OFFSET mm', FLANGE_OFFSET*1000)
print('FLANGE_WRIST\n', np.round(FLANGE_WRIST,3))
