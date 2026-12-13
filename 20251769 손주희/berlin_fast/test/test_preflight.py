"""Exercise the proposed starting pose without replacing the deployed YAML."""
from pathlib import Path

import numpy as np
from f110_gym.envs.laser_models import ScanSimulator2D
from race_manager.track import Track, crossed_forward

from berlin_fast.racer import ScanLocalization, TrackMap, direction

MAP = Path(__file__).resolve().parents[2] / 'stack_master/maps/berlin'


def test_berlin_start_crossing():
    start = np.array([6.082, -10.535, -1.7291])
    track = Track(str(MAP / 'global_waypoints.json'))
    filename = MAP / 'berlin.yaml'
    scanner = ScanSimulator2D(1080, 4.7)
    scanner.set_map(str(filename), '.png')
    rays = direction(np.linspace(-2.35, 2.35, 1080))
    rng = np.random.default_rng(3571)
    localizer = ScanLocalization(TrackMap(filename), start)
    estimates = []
    for i in range(21):
        truth = start.copy()
        truth[:2] += i * 0.04 * direction(start[2])
        laser = truth.copy()
        laser[:2] += 0.27 * direction(truth[2])
        ranges = scanner.scan(laser, rng)
        valid = (ranges > 0.03) & (ranges < 13.)
        points = ranges[valid, None] * rays[valid] + [0.27, 0.]
        assert localizer.update(points[::4], i * 0.04)
        assert np.linalg.norm(localizer.pose[:2] - truth[:2]) < 0.05
        assert abs(localizer.pose[2] - truth[2]) < 0.03
        estimates.append(localizer.pose[:2].copy())
    assert sum(crossed_forward(a, b, *track.finish_line())
               for a, b in zip(estimates, estimates[1:])) == 1


def test_scan_equations_match_vectorized_reference():
    from scipy.ndimage import map_coordinates
    from berlin_fast.racer import scan_equations, transform

    rng = np.random.default_rng(86)
    grid = rng.standard_normal((20, 32)) * 0.12
    gy, gx = np.gradient(grid)
    pose = np.array([0.3, -0.2, 1.1])
    origin = np.array([-2., -2.5])
    yaw = 0.2
    axes = direction(np.array([yaw + np.pi / 2, yaw])) / 0.2
    points = rng.standard_normal((400, 2))[::4]
    hessian, rhs, count = scan_equations(points, pose, origin, axes, grid, gx, gy, yaw)
    world = transform(points, pose)
    pixels = axes @ (world - origin).T - 0.5
    residual = map_coordinates(grid, pixels, order=1, cval=-1)
    mask = abs(residual) < 0.22
    assert mask.sum() == count
    gradients = np.column_stack([map_coordinates(g, pixels[:, mask], order=1) for g in (gx, gy)])
    gradients = transform(gradients, np.array([0., 0., yaw]))
    arm = world[mask] - pose[:2]
    jacobian = np.column_stack((gradients, arm[:, 0]*gradients[:, 1] - arm[:, 1]*gradients[:, 0]))
    weights = np.minimum(1., 0.045 / np.maximum(abs(residual[mask]), 0.001))
    np.testing.assert_allclose(hessian, (jacobian.T * weights) @ jacobian + np.diag([0.8, 0.8, 2.]))
    np.testing.assert_allclose(rhs, -(jacobian.T * weights) @ residual[mask])


def test_sparse_lattice_matches_dense_search():
    from berlin_fast.racer import lattice_indices

    rng = np.random.default_rng(87)
    offsets = np.arange(-28, 29) * 0.08
    delta = abs(offsets[:, None] - offsets)
    edges = np.where(delta <= 0.241, 2.0 * delta + 8 * delta**2, np.inf)
    costs = rng.random((23, len(offsets)))
    costs[costs > 0.8] = np.inf
    costs[17] = np.inf
    value = costs[0].copy()
    parents = []
    for row in costs[1:17]:
        options = value[:, None] + edges
        parents.append(options.argmin(axis=0))
        value = options.min(axis=0) + row
    path = [value.argmin()]
    for parent in reversed(parents):
        path.append(parent[path[-1]])
    np.testing.assert_array_equal(lattice_indices(costs, costs[0], edges), path[::-1])
