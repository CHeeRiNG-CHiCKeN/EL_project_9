"""Speed envelope checks with paths of known curvature and width."""
import numpy as np
import pytest

from berlin_fast.racer import sprint_speed
from berlin_fast.mppi import ResidualMPPI


def speed(n=23, obstruction=None, heading_rate=0., yaw=0., cap=7.05, caution=False):
    arc = np.arange(n+1)*.30
    clearance = np.full(n, 1.)
    if obstruction is not None:
        clearance[obstruction] = .22
    return sprint_speed(arc, heading_rate * arc[1:], clearance, .19, heading_rate,
                        yaw, cap, 14.2, 8.6, caution)[0]


def test_sprint_straight_and_blind_end():
    assert speed() == 7.05
    assert speed(cap=4.5) == 4.5
    assert speed(n=3) < 2.1


def test_sprint_anticipates_narrow_passage():
    assert speed(obstruction=1) < speed(obstruction=7) < speed()
    assert speed(obstruction=1) < 3.


@pytest.mark.parametrize('sign', [-1, 1])
def test_sprint_yaw_and_corner_limits(sign):
    assert speed(yaw=sign*.9) == 1.25
    assert speed(yaw=sign*.6) == 2.5
    assert speed(heading_rate=sign*.8) < speed(heading_rate=sign*.4) < speed()


def test_stable_remains_default():
    args = (None, .33, .17145, .2032, .58, .27)
    stable = ResidualMPPI(*args)
    sprint = ResidualMPPI(*args, sprint=True)
    assert stable.stopping_factor == 6.8
    assert sprint.stopping_factor == 12.
    assert stable.safety_margin == sprint.safety_margin == .05


def test_obstructed_hairpin_brakes_early():
    assert speed(caution=True) == 3.65
    assert speed(obstruction=3, caution=True) < speed(obstruction=3)
