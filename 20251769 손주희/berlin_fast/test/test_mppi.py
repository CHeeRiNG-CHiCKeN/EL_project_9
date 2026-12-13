import numpy as np
import pytest

from berlin_fast.mppi import ResidualMPPI


class UniformMap:
    def __init__(self, distance):
        self.clearance = distance

    def distance(self, points):
        return np.full(points.shape[:-1], self.clearance)


def drive(turn, clearance=2.0, yaw=0.0, nominal=0.):
    controller = ResidualMPPI(UniformMap(clearance), 0.3302, 0.17145, 0.2032, 0.58, 0.27)
    arc = np.arange(21) * 0.1
    heading = yaw + np.where(arc[1:] > 1., turn, 0.)
    steps = np.column_stack((np.cos(heading), np.sin(heading))) * 0.1
    path = np.vstack(([0., 0.], np.cumsum(steps, axis=0)))
    return controller.command(np.array([0., 0., yaw]), 0.5, 0., nominal, 1., path, arc,
                              None, 0., 4.8)


@pytest.mark.parametrize('sign', [-1, 1])
def test_preview_across_yaw_wrap(sign):
    speed, steering = drive(sign * 1.3, yaw=sign * 3.)
    assert speed > 0.
    assert 0.1 < sign * steering <= 0.418


def test_straight_path():
    assert abs(drive(0.)[1]) < 0.05


def test_blocked_turn_brakes():
    assert drive(1.3, clearance=0.1)[0] == 0.


def test_escape_requires_clearance_gain():
    class Corridor:
        def distance(self, points):
            return 0.19 + 0.3 * (points[..., 0] + 0.1884)

    controller = ResidualMPPI(Corridor(), 0.3302, 0.17145, 0.2032, 0.58, 0.27)
    arc = np.linspace(0., 2., 21)
    path = np.column_stack((arc, np.zeros_like(arc)))

    def command(stamp):
        return controller.command(np.zeros(3), 0., 0., 0., 1., path, arc, None, stamp, 4.8)

    assert command(0.)[0] == 0.
    speed, steering = command(0.3)
    assert 0. < speed <= 0.55
    assert abs(steering) <= 0.418
    controller.map = UniformMap(0.19)
    assert command(0.4)[0] == 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_hairpin_preview_steers_earlier_than_moderate_turn(sign):
    moderate = drive(sign * 1.3)[1]
    sharp = drive(sign * 2.1)[1]
    assert sign * sharp > sign * moderate + 0.1
    assert abs(sharp) <= 0.418


@pytest.mark.parametrize('sign', [-1, 1])
def test_hairpin_avoids_unwinding_toward_entry_lane(sign):
    speed, steering = drive(sign * 1.9, nominal=-sign * 0.15)
    assert speed > 0.
    assert 0.25 < sign * steering <= 0.418
