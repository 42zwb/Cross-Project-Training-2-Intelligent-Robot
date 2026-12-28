"""Exercise the real TF cache and rclpy clock notifications, without DDS."""
import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from fleet_control.ros_runtime import PeerTransformBuffer


def sample(parent, child, stamp):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.header.stamp.sec = stamp
    tf.transform.rotation.w = 1.
    return tf


@pytest.mark.parametrize('jump', [120, -120])
def test_sensor_tf_recovers_immediately_after_jump_and_rollback(jump):
    clock = Clock(clock_type=ClockType.ROS_TIME)
    clock._set_ros_time_is_active(True)
    clock.set_ros_time_override(Time(seconds=5081))
    buffer = PeerTransformBuffer(clock)
    buffer.set_transform_static(sample('base', 'laser', 0), 'static')
    buffer.set_transform(sample('map', 'odom', 5081), 'slam')
    buffer.set_transform(sample('odom', 'base', 5081), 'wheel')
    assert buffer.can_transform('map', 'laser', Time())
    clock.set_ros_time_override(Time(seconds=5081, nanoseconds=60_000_000))
    assert buffer.can_transform('map', 'laser', Time())
    clock.set_ros_time_override(Time(seconds=5081+jump))
    assert not buffer.can_transform('map', 'laser', Time())
    bad = sample('map', 'odom', 5081+jump)
    buffer.set_transform(bad, 'slam')
    assert buffer.can_transform('map', 'odom', Time())
    clock.set_ros_time_override(Time(seconds=5084))
    assert not buffer.can_transform('map', 'odom', Time())
    if jump > 0:
        buffer.set_transform(bad, 'late')
        assert not buffer.can_transform('map', 'odom', Time())
    buffer.set_transform(sample('map', 'odom', 5084), 'slam')
    buffer.set_transform(sample('odom', 'base', 5084), 'wheel')
    assert buffer.lookup_transform('map', 'laser', Time()).header.stamp.sec == 5084
