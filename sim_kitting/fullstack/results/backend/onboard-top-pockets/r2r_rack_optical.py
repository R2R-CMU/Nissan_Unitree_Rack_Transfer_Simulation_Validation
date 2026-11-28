"""Measure a released part in the rack's frame using landmarks from the same exposure."""
import cv2
import numpy as np

from sim_kitting.fullstack.onboard_vision import OPTICAL_FROM_GL


def rack_optical_pose(vision, frame, landmarks, estimated_eye, estimated_rotation):
    corners, ids, _ = vision.tags.detectMarkers(frame.rgb)
    if ids is None:
        return None
    readings=[(landmarks[int(i)],xy.reshape(4,2)) for i,xy in zip(ids.ravel(),corners)
              if int(i) in landmarks]
    if len(readings)<2:
        return None
    points=np.concatenate([p for p,_ in readings]).astype('float64')
    pixels=np.concatenate([p for _,p in readings]).astype('float64')
    K=frame.intrinsics()
    cv_from_world=(estimated_rotation@OPTICAL_FROM_GL).T
    rvec=cv2.Rodrigues(cv_from_world)[0]
    tvec=-cv_from_world@estimated_eye
    ok,rvec,tvec,inliers=cv2.solvePnPRansac(points,pixels,K,None,rvec,tvec.reshape(3,1),
                                           useExtrinsicGuess=True,iterationsCount=50,
                                           reprojectionError=2.0,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or inliers is None or len(inliers)<8:
        return None
    obj,uv=points[inliers.ravel()],pixels[inliers.ravel()]
    rvec,tvec=cv2.solvePnPRefineLM(obj,uv,K,None,rvec,tvec)
    cv_from_world=cv2.Rodrigues(rvec)[0]
    observed_eye=-cv_from_world.T@tvec.ravel()
    projection=cv2.projectPoints(obj,rvec,tvec,K,None)[0].reshape(-1,2)
    if (np.linalg.norm(uv-projection,axis=1).mean()>1.0 or
            np.linalg.norm(observed_eye-estimated_eye)>.18 or
            (obj@cv_from_world.T+tvec.ravel())[:,2].min()<=0):
        return None
    return observed_eye,cv_from_world.T@OPTICAL_FROM_GL
