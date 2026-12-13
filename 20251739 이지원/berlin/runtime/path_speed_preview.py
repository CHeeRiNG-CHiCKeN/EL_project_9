"""Speed envelope from an ordered path, its curvature, and braking distance."""
import math
import numpy as np


def visibility_speed_limit(path, pose, ranges, angle_min, angle_increment,
                           range_max, braking=4., reserve=.45, laser_offset=.27):
    """Brake within the visible prefix of the planned path using LiDAR only."""
    path=np.asarray(path,dtype=float)
    pose=np.asarray(pose,dtype=float).reshape(-1)
    ranges=np.asarray(ranges,dtype=float)
    if (path.ndim!=2 or path.shape[1]<2 or len(pose)<3 or len(path)<3
            or ranges.ndim!=1 or len(ranges)<3
            or not np.isfinite(path[:,:2]).all() or not np.isfinite(pose[:3]).all()
            or not math.isfinite(angle_min) or not math.isfinite(angle_increment)
            or angle_increment<=0 or braking<=0):
        return 0.
    nearest=int(np.argmin(np.sum((path[:,:2]-pose[:2])**2,axis=1)))
    xy=path[nearest:,:2]
    if len(xy)<3:return 0.
    distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    c,s=np.cos(pose[2]),np.sin(pose[2])
    delta=xy-(pose[:2]+laser_offset*np.array([c,s]))
    angle=np.arctan2(-s*delta[:,0]+c*delta[:,1],c*delta[:,0]+s*delta[:,1])
    index=np.rint((angle-angle_min)/angle_increment).astype(int)
    in_view=(index>=0)&(index<len(ranges))
    observed=ranges[np.clip(index,0,len(ranges)-1)]
    observed=np.where(np.isposinf(observed),range_max,observed)
    visible=in_view&np.isfinite(observed)&(observed>.1)&(
        np.linalg.norm(delta,axis=1)<=observed-.10)
    relevant=(distance>=.5)&(distance<=8.)
    hidden=np.flatnonzero(relevant&~visible)
    if not len(hidden):return math.inf
    stopping_distance=max(0.,float(distance[hidden[0]])-reserve)
    return math.sqrt(2.*braking*stopping_distance)


def passing_limit(objects, ego, path_sd, length, speed):
    """Brake for observed static footprints until the local path clears them."""
    if not objects or ego is None or path_sd is None or not length:
        return math.inf
    s,d = ego[:2]
    stations,offsets = path_sd
    rel = (stations-s+length/2)%length-length/2
    error = d-offsets[np.argmin(abs(rel))]
    limit = math.inf
    for obj in objects:
        if not obj.is_static:
            continue
        ahead = (obj.s_center-s+length/2)%length-length/2
        half = ((obj.s_end-obj.s_start)%length)*.5
        if ahead+half<=0. or ahead-half>8.:
            continue
        # Predict lateral clearance over the whole perceived interval. Include
        # residual tracking error when too close for PP to remove it.
        idx = abs(rel-ahead)<=half+.28
        if not np.any(idx):
            continue
        footprint = offsets[idx]
        bias = error*math.exp(-max(0.,ahead-half)/1.1)
        gap=max(obj.d_right-max(footprint)-max(0.,bias),
                min(footprint)+min(0.,bias)-obj.d_left)-.155
        if gap>=.36:
            continue
        crossing = 0. if gap<=0. else .55+11.*gap
        room=max(0.,ahead-half-.38-.11*max(speed,0.))
        limit=min(limit,math.sqrt(crossing**2+2.*5.0*room))
    return limit


def pursuit_target(xy, position, lookahead):
    """Project onto the polyline and advance by actual path arc length."""
    xy = np.asarray(xy, dtype=float)
    point = np.asarray(position, dtype=float).reshape(-1)[:2]
    if len(xy) < 2 or not np.isfinite(xy).all() or not np.isfinite(point).all():
        raise ValueError('Invalid pursuit path or position')
    delta = np.diff(xy, axis=0)
    length = np.linalg.norm(delta, axis=1)
    u = np.clip(np.sum((point-xy[:-1])*delta, axis=1) /
                np.maximum(length**2, 1e-12), 0., 1.)
    nearest = np.argmin(np.sum((xy[:-1]+u[:,None]*delta-point)**2,axis=1))
    arc = np.r_[0.,np.cumsum(length)]
    goal = arc[nearest]+u[nearest]*length[nearest]+lookahead
    target = np.array([np.interp(goal,arc,col) for col in xy.T])
    return target, max(.1,float(np.linalg.norm(target-point)))


def preview_speed_limit(path, position, speed, lateral_accel, braking=6.0,
                        reaction_time=0.15, front_reserve=0.35):
    """Path columns are x, y, reference speed, followed by optional fields."""
    path = np.asarray(path, dtype=float)
    position = np.asarray(position, dtype=float).reshape(-1)
    if lateral_accel <= 0 or braking <= 0:
        raise ValueError('Acceleration limits must be positive')
    if path.ndim != 2 or path.shape[1] < 3 or len(position) < 2:
        return 0.0
    if not np.isfinite(path[:, :3]).all() or not np.isfinite(position[:2]).all():
        return 0.0
    if len(path) < 3:
        return math.inf

    nearest = int(np.argmin(np.sum((path[:, :2] - position[:2]) ** 2, axis=1)))
    path = path[nearest:]
    if len(path) < 3:
        return math.inf
    spacing = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    path = path[np.r_[True, spacing > 1e-4]]
    if len(path) < 3:
        return math.inf
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    tangent = np.gradient(path[:, :2], distance, axis=0)
    heading = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    curvature = np.abs(np.gradient(heading, distance))
    corner_speed = np.sqrt(lateral_accel / np.maximum(curvature, 1e-4))
    target = np.minimum(np.maximum(path[:, 2], 0.0), corner_speed)

    speed = max(0.0, float(speed))
    reserve = front_reserve + reaction_time * speed
    horizon = max(4.0, speed * speed / (2 * braking) + reserve + 1.0)
    active = distance <= horizon
    braking_distance = np.maximum(distance[active] - reserve, 0.0)
    limit = np.sqrt(target[active] ** 2 + 2 * braking * braking_distance)
    return float(np.min(limit))
