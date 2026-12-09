"""Headless GraspGen-X inference on a mesh (stubs the viser GUI import). Usage:
ggx_mesh.py <mesh> <scale> <gripper> <out.npz> [num_grasps] [seed]. Saves object-frame grasp poses [K,4,4] + scores."""
import sys,types,os

R='/home/r2r/.local/share/r2r-grasp-lib/GraspGenX'; sys.path.insert(0,R+'/scripts')
import numpy as np, trimesh, trimesh.transformations as tra, torch
if os.environ.get('GGX_CPU')=='1':   # keep off the shared GPU: route every .cuda()/'cuda' placement to the CPU
    torch.nn.Module.cuda=lambda self,*a,**k:self; torch.Tensor.cuda=lambda self,*a,**k:self
    _to=torch.Tensor.to
    def _cpu_to(self,*a,**k):
        a=tuple('cpu' if (isinstance(x,str) and x.startswith('cuda')) or (isinstance(x,torch.device) and x.type=='cuda') else x for x in a)
        if 'device' in k and str(k['device']).startswith('cuda'): k['device']='cpu'
        return _to(self,*a,**k)
    torch.Tensor.to=_cpu_to
    _mto=torch.nn.Module.to
    torch.nn.Module.to=lambda self,*a,**k:_mto(self,*tuple('cpu' if str(x).startswith('cuda') else x for x in a),**{kk:('cpu' if kk=='device' and str(vv).startswith('cuda') else vv) for kk,vv in k.items()})
from graspgenx.grasp_server import GraspGenXSampler
from demo_object_pc import _resolve_default_checkpoints, load_model_cfg
mesh,scale,grip,out=sys.argv[1],float(sys.argv[2]),sys.argv[3],sys.argv[4]
n=int(sys.argv[5]) if len(sys.argv)>5 else 400; seed=int(sys.argv[6]) if len(sys.argv)>6 else 0
torch.manual_seed(seed); np.random.seed(seed)
ck=_resolve_default_checkpoints(); cfg=load_model_cfg(os.path.join(ck,'gen'),os.path.join(ck,'dis'),None,None)
S=GraspGenXSampler(cfg,grip,assets_dir=R+'/assets')
obj=trimesh.load(mesh); obj.apply_scale(scale)
xyz,_=trimesh.sample.sample_surface(obj,3500,seed=seed); xyz=np.asarray(xyz); mu=xyz.mean(0)
import time; t=time.time()
g,c=GraspGenXSampler.run_inference(xyz-mu,S,grasp_threshold=-1.0,num_grasps=n,topk_num_grasps=-1,remove_outliers=False)
dt=time.time()-t
g=g.cpu().numpy(); c=c.cpu().numpy(); g[:,3,3]=1; g[:,:3,3]+=mu
np.savez(out,poses=g.astype(np.float32),scores=c,scale=scale,gripper=grip,seconds=dt,device=str(next(iter(S.__dict__.values())) if False else ('cuda' if torch.cuda.is_available() else 'cpu')))
print(f'{len(g)} grasps, scores {c.min():.3f}-{c.max():.3f} median {np.median(c):.3f}, inference {dt:.1f} s')
