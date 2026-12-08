"""Robust scan-to-scan motion; no map, PF pose, command or truth inputs."""
import numpy as np
from scipy.spatial import cKDTree


def align_scans(previous,current,initial):
    """Transform current laser points into the previous laser frame."""
    previous,current=np.asarray(previous),np.asarray(current)
    if len(previous)<40 or len(current)<40:return None
    tangent=np.roll(previous,-2,axis=0)-np.roll(previous,2,axis=0)
    norm=np.linalg.norm(tangent,axis=1)
    normals=np.column_stack((-tangent[:,1],tangent[:,0]))/np.maximum(norm[:,None],1e-9)
    tree=cKDTree(previous);pose=np.array(initial,dtype=float)
    for _ in range(10):
        c,s=np.cos(pose[2]),np.sin(pose[2])
        rotated=current@np.array([[c,s],[-s,c]])
        transformed=rotated+pose[:2]
        distance,index=tree.query(transformed)
        mask=(distance<.6)&(index>2)&(index<len(previous)-3)&(norm[index]>.02)
        if mask.sum()<40:return None
        n=normals[index[mask]];p=rotated[mask]
        residual=np.sum(n*(transformed[mask]-previous[index[mask]]),axis=1)
        keep=np.abs(residual)<=max(.02,float(np.quantile(np.abs(residual),.8)))
        n,p,residual=n[keep],p[keep],residual[keep]
        jacobian=np.column_stack((n[:,0],n[:,1],-n[:,0]*p[:,1]+n[:,1]*p[:,0]))
        # Reject translation along an unobservable corridor, rather than
        # emitting a plausible-looking speed from a singular fit.
        if np.linalg.cond(jacobian.T@jacobian)>1e5:return None
        step=np.linalg.lstsq(jacobian,-residual,rcond=None)[0]
        pose+=step
        if np.linalg.norm(step)<1e-5:break
    if np.quantile(np.abs(residual),.8)>.12:return None
    return pose


class ScanMotion:
    def __init__(self):
        self.previous=None
        self.stamp=None

    def update(self,ranges,angle_min,angle_step,stamp,speed,yaw_rate):
        ranges=np.asarray(ranges,dtype=float)[::3]
        angles=angle_min+np.arange(len(ranges))*angle_step*3
        good=np.isfinite(ranges)&(ranges>.2)&(ranges<20.)
        points=np.column_stack((ranges[good]*np.cos(angles[good]),ranges[good]*np.sin(angles[good])))
        if self.stamp is None:
            self.previous,self.stamp=points,stamp;return None
        dt=stamp-self.stamp
        if dt<.08:return None
        previous=self.previous
        self.previous,self.stamp=points,stamp
        if dt>.3 or dt<=0:return None
        angle=yaw_rate*dt
        # Forward base motion plus the known laser lever arm during turning.
        initial=[speed*dt*np.cos(angle/2)+.27*(np.cos(angle)-1),
                 speed*dt*np.sin(angle/2)+.27*np.sin(angle),angle]
        pose=align_scans(previous,points,initial)
        if pose is None:return None
        base_x=pose[0]-.27*(np.cos(pose[2])-1)
        base_y=pose[1]-.27*np.sin(pose[2])
        velocity=(base_x*np.cos(pose[2]/2)+base_y*np.sin(pose[2]/2))/dt
        if not np.isfinite(velocity) or not -.5<=velocity<=12.:return None
        return float(velocity)
