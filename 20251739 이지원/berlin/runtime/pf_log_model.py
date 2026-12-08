"""Numerically stable LiDAR likelihood and circular pose statistics."""
import numpy as np


def beam_weights(observed, predicted, table, resolution, squash, skip_dynamic=False):
    observed, predicted = np.asarray(observed), np.asarray(predicted)
    if predicted.ndim != 2 or observed.shape != (predicted.shape[1],):
        raise ValueError('Expected particle-by-beam predicted ranges')
    if resolution <= 0 or squash <= 0 or len(table) < 2:
        raise ValueError('Invalid sensor model parameters')
    maximum = len(table)-1
    measured = np.nan_to_num(observed/resolution, nan=maximum, posinf=maximum, neginf=0)
    ranges = np.nan_to_num(predicted/resolution, nan=maximum, posinf=maximum, neginf=0)
    measured = np.clip(np.rint(measured),0,maximum).astype(np.intp)
    ranges = np.clip(np.rint(ranges),0,maximum).astype(np.intp)
    keep = np.ones(len(observed),dtype=bool)
    if skip_dynamic:
        # Ignore beams inconsistent with most particles (e.g. movable objects).
        # If the whole cloud disagrees, retain all beams to allow recovery.
        agreement = np.mean(np.abs(predicted-observed[None,:]) < .5,axis=0)
        candidate = agreement >= .3
        if np.mean(candidate) >= .3:
            keep = candidate
    likelihood = np.maximum(table[measured[None,keep],ranges[:,keep]],np.finfo(float).tiny)
    log_weight = np.log(likelihood).sum(axis=1)/squash
    log_weight -= np.max(log_weight)
    weights = np.exp(log_weight)
    return weights/weights.sum()


def circular_pose(particles, weights):
    particles, weights = np.asarray(particles), np.asarray(weights)
    yaw = np.arctan2(weights @ np.sin(particles[:,2]),weights @ np.cos(particles[:,2]))
    return np.array([weights @ particles[:,0],weights @ particles[:,1],yaw])
