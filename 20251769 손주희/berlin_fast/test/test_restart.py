"""Restart after a manual move (/initialpose): localization must lock onto the
new place from an imprecise operator pose, without any ground-truth topic."""
from pathlib import Path

import numpy as np
from f110_gym.envs.laser_models import ScanSimulator2D

from berlin_fast.racer import ScanLocalization, TrackMap, direction

MAP = Path(__file__).resolve().parents[2] / 'stack_master/maps/berlin'
START = np.array([6.082, -10.535, -1.7291])


def scan_points(scanner, rays, truth, rng):
    laser = truth.copy()
    laser[:2] += 0.27 * direction(truth[2])
    ranges = scanner.scan(laser, rng)
    valid = (ranges > 0.03) & (ranges < 13.)
    return (ranges[valid, None] * rays[valid] + [0.27, 0.])[::4]


def test_relocalize_after_manual_move():
    filename = MAP / 'berlin.yaml'
    scanner = ScanSimulator2D(1080, 4.7)
    scanner.set_map(str(filename), '.png')
    rays = direction(np.linspace(-2.35, 2.35, 1080))
    rng = np.random.default_rng(6259)
    loc = ScanLocalization(TrackMap(filename), START)
    assert loc.update(scan_points(scanner, rays, START, rng), 0.0)

    # Car teleported 20 m away; operator click is 0.25 m and 0.12 rad off.
    truth = np.array([1.93, -13.92, -4.52 + 2 * np.pi])
    truth[2] = np.angle(np.exp(1j * truth[2]))
    click = truth + [0.18, -0.17, 0.12]
    loc.reset(click)
    assert loc.relocalize
    ok = False
    for i in range(5):
        ok = loc.update(scan_points(scanner, rays, truth, rng), 1.0 + 0.03 * i)
        if ok:
            break
    assert ok and not loc.relocalize
    assert np.linalg.norm(loc.pose[:2] - truth[:2]) < 0.08
    assert abs(np.angle(np.exp(1j * (loc.pose[2] - truth[2])))) < 0.05
    assert np.all(loc.velocity == 0.)

    # Normal tracking resumes from the new place.
    for i in range(1, 11):
        truth[:2] += 0.15 * direction(truth[2])
        assert loc.update(scan_points(scanner, rays, truth, rng), 1.2 + 0.03 * i)
    assert np.linalg.norm(loc.pose[:2] - truth[:2]) < 0.08


def test_without_reset_a_far_move_is_not_tracked():
    """Documents why /initialpose is needed: a 20 m jump is rejected."""
    filename = MAP / 'berlin.yaml'
    scanner = ScanSimulator2D(1080, 4.7)
    scanner.set_map(str(filename), '.png')
    rays = direction(np.linspace(-2.35, 2.35, 1080))
    rng = np.random.default_rng(6259)
    loc = ScanLocalization(TrackMap(filename), START)
    assert loc.update(scan_points(scanner, rays, START, rng), 0.0)
    truth = np.array([1.93, -13.92, np.angle(np.exp(1j * -4.52))])
    loc.update(scan_points(scanner, rays, truth, rng), 0.03)
    assert np.linalg.norm(loc.pose[:2] - truth[:2]) > 1.0
