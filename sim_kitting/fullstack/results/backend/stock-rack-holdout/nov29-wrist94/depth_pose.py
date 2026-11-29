"""Measure what the hatch wrist images can resolve. Camera-frame RGB-D estimator; separate offline scorer."""
from pathlib import Path
import json
import cv2
import numpy as np
import mujoco
from sim_kitting.fullstack.onboard_labels import PrintedPartReader, _face_corners, retained_serial_faces
from sim_kitting.fullstack.onboard_replay import camera_frame


def estimate(frame, family, serial, decoder):
    quads,ids,_=decoder.detectMarkers(frame.rgb)
    if ids is None:return None
    first=400+5*(int(serial[-2:])-1);face=dict(retained_serial_faces(family));K=frame.intrinsics()
    refs=[];points=[]
    for id_, quad in zip(ids.flat,quads):
        if int(id_)-first not in face:continue
        raw=_face_corners(face[int(id_)-first]); pixel=quad.reshape(4,2).astype(float)
        H=cv2.getPerspectiveTransform(np.array([[-1,-1],[1,-1],[1,1],[-1,1]],dtype='float32'),pixel.astype('float32'))
        for a in (-.6,0,.6):
            for b in (-.6,0,.6):
                uvw=H@np.array([a,b,1]);u,v=uvw[:2]/uvw[2];x,y=np.rint([u,v]).astype(int)
                if not (1<=x<frame.depth.shape[1]-1 and 1<=y<frame.depth.shape[0]-1):continue
                patch=frame.depth[y-1:y+2,x-1:x+2];valid=patch[np.isfinite(patch)&(patch>.04)&(patch<2.)]
                if len(valid)<4:continue
                weights=.25*np.array([(1-a)*(1-b),(1+a)*(1-b),(1+a)*(1+b),(1-a)*(1+b)])
                refs.append(weights @ raw);points.append(np.median(valid)*np.linalg.solve(K,np.array([u,v,1.])))
    if len(points)<8:return None
    observed=np.asarray(points); known=np.asarray(refs)
    def fit(a,b):
        u,s,vh=np.linalg.svd((a-a.mean(axis=0)).T @ (b-b.mean(axis=0))); correction=np.eye(3);correction[2,2]=np.linalg.det(vh.T @ u.T);R=vh.T @ correction @ u.T
        return R,b.mean(axis=0) - R@a.mean(axis=0)
    R,t=fit(known,observed);good=np.linalg.norm(observed-(known@R.T+t),axis=1)<.006
    if good.sum()<8:return None
    R,t=fit(known[good],observed[good]);return {'position':t.tolist(),'rotation':R.tolist(),'samples':int(good.sum())}


def main():
    folder=Path.home()/'.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/stock-tags94-ba-4195496235-head-wrist-rgbd-s03'; study=Path(__file__).parent
    order=json.loads((folder/'work-order.json').read_text())['orders'][0];cv2.setNumThreads(1);detector=PrintedPartReader().detector; estimates=[]; n=0
    for row in json.loads((folder/'sensors/exposures.json').read_text()):
        if row['camera']!='wrist':continue
        n+=1; f=camera_frame(folder/'sensors',row)
        p=estimate(f, order['family'],order['serial'],detector)
        if p is not None:estimates.append(dict(t=row['t'],rgb=row['rgb'],**p))
    (study/'s03-wrist-camera-estimates.json').write_text(json.dumps(estimates,indent=2)+'\n')
    # All estimates above have been written in camera coordinates. Only now load the private scorer world.
    model=mujoco.MjModel.from_xml_path(str(folder/'scene.xml')); d=mujoco.MjData(model);scores=[]
    with np.load(folder/'trajectory.npz',allow_pickle=False) as trace:
        for e in estimates:
            i=np.argmin(np.abs(trace['time']-e['t']));assert abs(float(trace['time'][i])-e['t'])<.0001
            d.qpos[:]=trace['qpos'][i];mujoco.mj_forward(model,d)
            eye=d.cam('grasp_face_depth');body=d.body(order['serial']);world_from_eye=eye.xmat.reshape(3,3)@np.diag([1,-1,-1])
            p=world_from_eye.T@(body.xpos-eye.xpos);r=world_from_eye.T@body.xmat.reshape(3,3)
            scores.append(dict(t=e['t'],mm=float(1000*np.linalg.norm(np.array(e['position'])-p)),deg=float(np.rad2deg(np.arccos(np.clip((np.trace(np.array(e['rotation']).T@r)-1)/2,-1,1)))),phase=str(trace['phase'][i])))
    def stats(items):return {k:{'median':float(np.median([x[k] for x in items])),'p95':float(np.quantile([x[k] for x in items],.95))} for k in ('mm','deg')} if items else None
    phases={p:{'n':len(g:=[x for x in scores if x['phase']==p]),'error':stats(g)} for p in sorted({x['phase'] for x in scores})}
    summary=dict(scope='Post-hoc feasibility of camera-frame depth fitting to the three retained serial faces. No change to the control algorithm and no closed-loop claim.',wrist_exposures=n,estimates=len(estimates),score=stats(scores),by_phase=phases,rows=scores)
    (study/'s03-wrist-camera-errors.json').write_text(json.dumps(summary,indent=2)+'\n');print(summary['estimates'],summary['score'],phases)

if __name__=='__main__':main()
