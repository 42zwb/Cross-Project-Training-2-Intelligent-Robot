from types import SimpleNamespace
from fleet_control.local_safety import fresh_sensor


def test_world_pause_expires_even_when_ros_clock_matches_last_sensor_stamp():
    stamp = SimpleNamespace(sec=10, nanosec=0)
    ros_now = 10_000_000_000
    assert fresh_sensor(.12, stamp, 1., 1.12, ros_now)
    assert not fresh_sensor(.4, stamp, 1., 1.4, ros_now)
    # Same-stamp traffic is fresh by receipt, but the sensor stopped progressing.
    assert not fresh_sensor(.01, stamp, 1., 1.41, ros_now)
    assert not fresh_sensor(.01, stamp, 1., 1.01, ros_now+500_000_000)
