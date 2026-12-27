import math

from rclpy.time import Time
from tf2_ros import TransformException


def stamp_nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def fresh_base_transform(buffer, frame, now_ns):
    """Return a current, finite transform from the given frame to base_link."""
    try:
        transform = buffer.lookup_transform(frame, 'base_link', Time())
    except TransformException:
        return None
    stamp_ns = stamp_nanoseconds(transform.header.stamp)
    t, q = transform.transform.translation, transform.transform.rotation
    if (stamp_ns <= 0 or not now_ns - 500_000_000 <= stamp_ns <= now_ns + 100_000_000
            or not all(math.isfinite(value) for value in (t.x, t.y, t.z, q.x, q.y, q.z, q.w))
            or not 0.99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
        return None
    return transform
