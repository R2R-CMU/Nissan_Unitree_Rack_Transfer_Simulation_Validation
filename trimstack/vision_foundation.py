"""Offline research comparison. Requires the separately licensed FoundationPose environment.
No model files, weights or proprietary code are included with this adapter.
Run against vision_test sensor packets. Input mask comes from measured depth and a nominal rack map.
"""
import json,os,sys,time
from pathlib import Path
import numpy as np
if __package__:
    from .vision import _inputs,intrinsics,mask_points
else:
    from vision import _inputs,intrinsics,mask_points
from scipy.spatial.transform import Rotation

def run(dataset,fp):
    src=fp/'FoundationPose'
    sys.path[:0]=[str(src),str(src/'mycpp'/'build')]
    for env,name in [('TMPDIR','tmp'),('XDG_CACHE_HOME','xdg'),('CUDA_CACHE_PATH','nv'),('TORCH_EXTENSIONS_DIR','torch_ext'),('WARP_CACHE_PATH','warp')]:
        os.environ[env]=str(fp/'cache'/name)
    import torch,trimesh
    from estimater import FoundationPose,ScorePredictor,PoseRefinePredictor,dr,set_seed
    set_seed(0)
    gl=dr.RasterizeCudaContext()
    scorer=ScorePredictor()
    refiner=PoseRefinePredictor()
    out=[]
    previous=''
    for name in ['observe_S01','observe_S07','nominal_S13','nominal_S19','nominal_S25','nominal_S28']:
        packet=np.load(dataset/'packets'/(name+'.npz'),allow_pickle=False)
        spec=json.loads(str(packet['spec']))
        s,p,path,T=_inputs(spec)
        rgb=packet['rgb'];depth=packet['depth'];K=intrinsics(depth.shape)
        mask,_=mask_points(rgb,depth,s,T,K)
        if path!=previous:
            mesh=trimesh.load_mesh(path)
            est=FoundationPose(model_pts=mesh.vertices,model_normals=mesh.vertex_normals,mesh=mesh,
                scorer=scorer,refiner=refiner,glctx=gl,debug=0,debug_dir=str(dataset/'fpdebug'))
            previous=path
        roll=90 if s['mode']=='hang' else 0
        guess=T[:3,:3]@Rotation.from_euler('x',roll,degrees=True).as_matrix()
        angles=np.array([[x,y,z] for x in [-20,-10,0,10,20] for y in [-2,0,2] for z in [-1,0,1]])
        grid=np.tile(np.eye(4),(len(angles),1,1))
        grid[:,:3,:3]=guess@Rotation.from_euler('xyz',angles,degrees=True).as_matrix()
        est.rot_grid=torch.as_tensor(grid,device='cuda',dtype=torch.float32)
        est.poses=None
        start=time.perf_counter()
        pose=est.register(K=K,rgb=rgb,depth=depth,ob_mask=mask,iteration=5)
        torch.cuda.synchronize()
        out.append(dict(name=name,elapsed_ms=1000*(time.perf_counter()-start),
                   valid=bool(est.poses is not None and np.isfinite(pose).all()),
                   mask_pixels=int(mask.sum()),T=np.asarray(pose).tolist()))
        print(name,out[-1]['elapsed_ms'],flush=True)
    gt=json.loads((dataset/'truth.json').read_text())
    for row in out:
        if row['valid']:
            T=np.array(row.pop('T')); ref=np.array(gt[row['name']]['T'])
            row['mm']=float(np.linalg.norm(T[:3,3]-ref[:3,3])*1e3)
            row['deg']=float(np.degrees(Rotation.from_matrix(T[:3,:3].T@ref[:3,:3]).magnitude()))
    (dataset/'fp.json').write_text(json.dumps(out,indent=2,allow_nan=False))

if __name__=='__main__':run(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve())

