"""Regression checks using the Berlin hairpin and recorded vehicle poses."""
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree

from berlin_fast.racer import LatticePlanner, ResidualMPPI, TrackMap, direction, transform

MAP = Path(__file__).resolve().parents[2] / 'stack_master/maps/berlin'


@pytest.fixture(scope='module')
def track():
    return TrackMap(MAP / 'berlin.yaml')


def test_blocked_exit_uses_outside_and_retains_entry(track):
    planner = LatticePlanner(track, MAP / 'global_waypoints.json', 0.2032, 0.58)
    box = np.mgrid[-0.15:0.151:0.015, -0.15:0.151:0.015].reshape(2, -1).T
    obstacle = cKDTree(transform(box, np.array([-1.9786, -3.928, 3.115])))
    for pose in ([-0.32, -4.11, -54.64], [-1.25, -3.71, -53.30]):
        path, clearance, _ = planner.plan(np.array(pose), obstacle)
        assert len(path) >= 3
        assert np.all(clearance >= planner.radius)
        assert path[np.argmin(abs(path[:, 0] + 1.98)), 1] > -3.6


def test_sustained_turn_checks_swept_clearance(track):
    controller = ResidualMPPI(track, 0.3302, 0.17145, 0.2032, 0.58, 0.27)
    pose = np.array([-1.40, -3.26, -60.05])
    gap = controller.footprint_margin(pose[:2], direction(pose[2]), None)
    speed, angle = controller.escape_arc(pose, 0., 0.418, 0.418, 0.55, None, gap)
    assert 0. < speed <= 0.55
    assert angle > 0.35
    assert controller.clearance >= 0.025
    wall = cKDTree([pose[:2] + 0.5 * direction(pose[2])])
    assert controller.escape_arc(pose, 0., 0.418, 0.418, 0.55, wall, gap) is None


def test_drive_never_publishes_reverse():
    from types import SimpleNamespace
    from berlin_fast.racer import Racer

    messages = []
    from builtin_interfaces.msg import Time
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    node = SimpleNamespace(get_clock=lambda: clock, drive=SimpleNamespace(publish=messages.append))
    Racer.command(node, -0.2, 0.)
    Racer.command(node, 0.5, 0.)
    assert [msg.drive.speed for msg in messages] == [0., 0.5]


def test_outer_obstacle_uses_inside_and_clears_hint(track):
    planner = LatticePlanner(track, MAP / 'global_waypoints.json', 0.2032, 0.58)
    box = np.mgrid[-0.15:0.151:0.015, -0.15:0.151:0.015].reshape(2, -1).T
    cloud = cKDTree(transform(box, np.array([-1.378, -3.491, 3.325])))
    pose = np.array([-0.84, -5.13, -5.11])
    path, clearance, _ = planner.plan(pose, cloud)
    assert planner.exit_line is not None
    assert np.all(clearance >= planner.radius)
    assert path[np.argmin(abs(path[:, 0] + 1.378)), 1] < -3.9
    planner.plan(pose, None)
    assert planner.exit_line is None


@pytest.mark.parametrize("pose, obstacle", [
    ([-0.70, -5.09, -5.34], [-1.976, -3.828, 3.115]),
    ([-0.80, -5.09, -5.36], [-2.480, -4.025, 3.524]),
])
def test_open_outside_before_hairpin_apex(track, pose, obstacle):
    """Lap nine of the 6259 and 5179 runs, before the steering limit."""
    planner = LatticePlanner(track, MAP / 'global_waypoints.json', 0.2032, 0.58)
    box = np.mgrid[-0.15:0.151:0.015, -0.15:0.151:0.015].reshape(2, -1).T
    cloud = cKDTree(transform(box, np.array(obstacle)))
    path, clearance, _ = planner.plan(np.array(pose), cloud)
    assert planner.exit_line is None
    assert np.all(clearance >= planner.radius)
    assert path[np.argmin(abs(path[:, 0] - obstacle[0])), 1] > obstacle[1] + 0.30


@pytest.mark.parametrize('ends', [(-0.1884, 0.1884), (-0.1884, 0.3134)])
def test_body_clearance_matches_explicit_disc_queries(track, ends):
    rng = np.random.default_rng(6259)
    points = rng.uniform([-3., -6.], [0., -3.], size=(23, 57, 2))
    points[0, 0] = [100., 100.]
    axes = direction(rng.uniform(-np.pi, np.pi, size=(23, 1)))
    body = np.linspace(*ends, 5)
    footprint = points[..., None, :] + axes[..., None, :] * body[:, None]
    wall = track.distance(footprint).min(axis=-1)
    for cloud in (None, cKDTree(rng.normal([-1., -4.], 0.5, size=(160, 2)))):
        gap, obstacle = track.body_clearance(points, axes, body, cloud)
        ref = np.inf if cloud is None else cloud.query(footprint)[0].min(axis=-1)
        np.testing.assert_allclose(obstacle, ref, atol=1e-10)
        np.testing.assert_allclose(gap, np.minimum(wall, ref), atol=1e-10)
