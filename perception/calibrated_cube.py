"""Recover a floor-supported cube's top-face pose from calibrated image corners.

Requires measured intrinsics/extrinsics and cube size. Rejects faces inconsistent
with a square on z=side_m. Image angles are never used as world yaw directly.
"""
from dataclasses import dataclass
import math
import cv2
import numpy as np
from eecs149_robot.grasp_alignment import CubeObservation

@dataclass
class CameraCalibration:
    K: np.ndarray
    distortion: np.ndarray
    camera_to_base: np.ndarray
    origin_base_m: np.ndarray

    def __post_init__(self):
        self.K=np.asarray(self.K,dtype=float).reshape(3,3)
        self.distortion=np.asarray(self.distortion,dtype=float)
        self.camera_to_base=np.asarray(self.camera_to_base,dtype=float).reshape(3,3)
        self.origin_base_m=np.asarray(self.origin_base_m,dtype=float).reshape(3)
        if not all(np.isfinite(a).all() for a in (self.K,self.distortion,self.camera_to_base,self.origin_base_m)):
            raise ValueError('Calibration must be finite')
        if (self.K[0,0]<=0 or self.K[1,1]<=0 or self.origin_base_m[2]<=0
                or not np.allclose(self.camera_to_base.T@self.camera_to_base,np.eye(3),atol=1e-5)
                or not np.isclose(np.linalg.det(self.camera_to_base),1,atol=1e-5)):
            raise ValueError('Invalid camera intrinsics or rigid transform')

    def observation(self, face, base_pose, side_m, now):
        if not math.isfinite(side_m) or side_m<=0 or side_m>=self.origin_base_m[2]:
            raise ValueError('Cube size must be positive and below the camera')
        if min(face.get('edge_support',[0])) < .65:
            raise ValueError('Face edges are not supported')
        corners=np.asarray(face['face_corners_px'],float).reshape(4,2)
        if not np.isfinite(corners).all():
            raise ValueError('Invalid corners')
        uv=cv2.undistortPoints(corners[:,None,:],self.K,self.distortion).reshape(4,2)
        rays=np.column_stack([uv,np.ones(4)])@self.camera_to_base.T
        if np.any(rays[:,2]>=-1e-5):
            raise ValueError('Face rays do not intersect the cube-top plane ahead')
        distance=(side_m-self.origin_base_m[2])/rays[:,2]
        points=self.origin_base_m+rays*distance[:,None]
        edges=np.roll(points[:,:2],-1,axis=0)-points[:,:2]
        lengths=np.linalg.norm(edges,axis=1)
        if np.any(np.abs(lengths/side_m-1)>.25):
            raise ValueError('Face dimensions disagree with the calibrated cube size')
        unit=edges/lengths[:,None]
        if np.max(np.abs(np.sum(unit*np.roll(unit,-1,axis=0),axis=1)))>.25:
            raise ValueError('Face is not a square on the calibrated top plane')
        angles=np.arctan2(edges[:,1],edges[:,0])
        yaw=math.atan2(np.sin(4*angles).mean(),np.cos(4*angles).mean())/4
        center=points[:,:2].mean(axis=0)
        c,s=math.cos(base_pose.theta),math.sin(base_pose.theta)
        return CubeObservation(face['color'],base_pose.x+c*center[0]-s*center[1],
            base_pose.y+s*center[0]+c*center[1],yaw+base_pose.theta,side_m,now)
