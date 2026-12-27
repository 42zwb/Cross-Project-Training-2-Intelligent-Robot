from pathlib import Path
import math
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from peer_network_evidence import stop_window


def sample(t, x=0., yaw=0.):
    return {'steady_time': t, 'robots': {'robot1': (x, 0., yaw)}}


def check(rows):
    return stop_window([sample(-.06)] + rows, 'robot1', 'steady_time')


def test_high_rate_requires_the_full_hold_without_decimation():
    frames = [sample(i*.062) for i in range(8)]
    assert not check(frames[:3])
    assert check(frames) == frames[:4]
    assert len(check([sample(0), sample(.10), sample(.18)])) == 3


@pytest.mark.parametrize('bad', [sample(.06, .003), sample(.06, 0., .009),
                                 sample(.06, math.nan), {'steady_time': .06, 'robots': {}},
                                 sample(0.)])
def test_bad_intermediate_sample_invalidates_hold(bad):
    assert not check([sample(0.), bad, sample(.12), sample(.20)])


def test_no_stop_from_sparse_or_incomplete_evidence():
    assert not check([sample(0.), sample(.20)])
    assert not check([sample(0.), sample(.11), sample(.361)])
    assert not check([sample(0.), sample(.06), sample(.12), sample(.179)])


def test_stop_after_motion_wraps_the_heading():
    samples = [sample(0., .02), sample(.06, yaw=math.pi),
               sample(.16, yaw=-math.pi+.001), sample(.25, yaw=math.pi)]
    assert check(samples) == samples[1:]
