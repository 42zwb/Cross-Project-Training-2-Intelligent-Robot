#!/usr/bin/env python3
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException

from .common import parse_cli_args


def create_initial_pose_publisher(node):
    """Create an AMCL-compatible publisher for the initial pose topic."""
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    return node.create_publisher(PoseWithCovarianceStamped, 'initialpose', qos)


def stamp_nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def make_initial_pose(x, y, yaw, *, xy_variance=0.25, yaw_variance=0.0685):
    """Build a map pose with planar uncertainty for the AMCL particle filter."""
    message = PoseWithCovarianceStamped()
    message.header.frame_id = 'map'
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.orientation.z = math.sin(yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(yaw / 2.0)
    message.pose.covariance[0] = xy_variance
    message.pose.covariance[7] = xy_variance
    message.pose.covariance[35] = yaw_variance
    return message


def matches_initial_pose(pose, x, y, yaw, seed_time_ns, now_ns):
    """Accept a matching, finite estimate from a scan after the seed was sent."""
    stamp = stamp_nanoseconds(pose.header.stamp)
    p, q = pose.pose.pose.position, pose.pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w, *pose.pose.covariance)
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if (pose.header.frame_id != 'map' or seed_time_ns <= 0 or stamp <= seed_time_ns
            or stamp > now_ns + 1_000_000_000 or now_ns - stamp > 2_000_000_000
            or not all(math.isfinite(value) for value in values)
            or any(pose.pose.covariance[index] < 0 for index in (0, 7, 14, 21, 28, 35))
            or not 0.99 <= norm <= 1.01):
        return False
    actual_yaw = math.atan2(2 * (q.w*q.z + q.x*q.y),
                            1 - 2 * (q.y*q.y + q.z*q.z))
    yaw_error = abs(math.atan2(math.sin(actual_yaw - yaw), math.cos(actual_yaw - yaw)))
    return math.hypot(p.x - x, p.y - y) <= 1.0 and yaw_error <= 0.8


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


def wait_for_initial_pose(node, publisher, message, pose, deadline):
    """Seed active AMCL, then wait for its scan update and the complete TF chain."""
    latest_amcl_pose = None

    def on_amcl_pose(update):
        nonlocal latest_amcl_pose
        latest_amcl_pose = update

    node.create_subscription(
        PoseWithCovarianceStamped, 'amcl_pose', on_amcl_pose,
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    lifecycle = node.create_client(GetState, 'amcl/get_state')
    nomotion_update = node.create_client(Empty, 'request_nomotion_update')
    buffer = Buffer()
    node.tf_listener = TransformListener(buffer, node)
    state_future = None
    active_checked_at = -math.inf
    next_state_check = 0.0
    next_seed = 0.0
    request_update_at = math.inf
    seed_time_ns = 0

    while rclpy.ok() and time.monotonic() < deadline:
        wall_now = time.monotonic()
        if state_future is not None and state_future.done():
            try:
                response = state_future.result()
                if response is not None and response.current_state.label == 'active':
                    active_checked_at = wall_now
                else:
                    active_checked_at = -math.inf
            except Exception:
                active_checked_at = -math.inf
            state_future = None
        if (state_future is None and wall_now >= next_state_check
                and lifecycle.service_is_ready()):
            state_future = lifecycle.call_async(GetState.Request())
            next_state_check = wall_now + 0.5

        now_ns = node.get_clock().now().nanoseconds
        if now_ns > 0 and wall_now - active_checked_at <= 2.0:
            confirmed = latest_amcl_pose is not None and matches_initial_pose(
                latest_amcl_pose, *pose, seed_time_ns, now_ns)
            if confirmed:
                transform = fresh_base_transform(buffer, 'map', now_ns)
                if (transform is not None
                        and stamp_nanoseconds(transform.header.stamp) >= seed_time_ns):
                    return True
            elif wall_now >= next_seed and publisher.get_subscription_count() > 0:
                odom = fresh_base_transform(buffer, 'odom', now_ns)
                if odom is not None:
                    # Use an existing odometry stamp so AMCL can integrate from it.
                    message.header.stamp = odom.header.stamp
                    latest_amcl_pose = None
                    # Confirmation must use a scan newer than the actual publication.
                    seed_time_ns = node.get_clock().now().nanoseconds
                    publisher.publish(message)
                    # Each publication resets the particle filter. Give it time for a scan.
                    request_update_at = wall_now + 0.5
                    next_seed = wall_now + 3.0
            elif wall_now >= request_update_at:
                # A stationary robot can need another scan after consuming an older one.
                if nomotion_update.service_is_ready():
                    nomotion_update.call_async(Empty.Request())
                request_update_at = math.inf
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
    return False


def main():
    parser = argparse.ArgumentParser(description='向 AMCL 发布初始位姿')
    parser.add_argument('x', nargs='?', type=float, default=0.0)
    parser.add_argument('y', nargs='?', type=float, default=0.0)
    parser.add_argument('yaw', nargs='?', type=float, default=0.0)
    parser.add_argument('--duration', type=float, default=4.0)
    parser.add_argument('--xy-stddev', type=float, default=0.5,
                        help='初始平面位置的标准差，单位 m')
    parser.add_argument('--yaw-stddev', type=float, default=math.sqrt(0.0685),
                        help='初始朝向的标准差，单位 rad')
    parser.add_argument('--wait-for-amcl', action='store_true',
                        help='等待 AMCL 激活、雷达更新和定位 TF，超时则报错')
    args = parse_cli_args(parser)
    if not math.isfinite(args.duration) or args.duration <= 0.0:
        parser.error('duration 必须是大于 0 的有限数值')
    if not all(math.isfinite(value) for value in (args.x, args.y, args.yaw)):
        parser.error('x、y 和 yaw 必须是有限数值')
    xy_variance = args.xy_stddev * args.xy_stddev
    yaw_variance = args.yaw_stddev * args.yaw_stddev
    if not (args.xy_stddev > 0.0 and args.yaw_stddev > 0.0
            and math.isfinite(xy_variance) and xy_variance > 0.0
            and math.isfinite(yaw_variance) and yaw_variance > 0.0):
        parser.error('位置、朝向标准差必须为正，且方差必须是有限数值')

    rclpy.init()
    node = Node('initial_pose_publisher')
    publisher = create_initial_pose_publisher(node)
    message = make_initial_pose(args.x, args.y, args.yaw,
                                xy_variance=xy_variance, yaw_variance=yaw_variance)

    node.get_logger().info(
        f'发布 AMCL 初始位姿: x={args.x:.2f}, y={args.y:.2f}, '
        f'yaw={args.yaw:.2f}')
    deadline = time.monotonic() + args.duration
    try:
        if args.wait_for_amcl:
            pose = (args.x, args.y, args.yaw)
            if wait_for_initial_pose(node, publisher, message, pose, deadline):
                node.get_logger().info('AMCL 已确认初始位姿。')
                return 0
            node.get_logger().error(
                f'{args.duration:.1f} 秒内 AMCL 初始位姿、生命周期或 map 到 base_link TF 未就绪；'
                '请检查地图、雷达、里程计和 AMCL。')
            return 1

        next_seed = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            wall_now = time.monotonic()
            now = node.get_clock().now()
            if now.nanoseconds > 0 and wall_now >= next_seed:
                message.header.stamp = now.to_msg()
                publisher.publish(message)
                next_seed = wall_now + 0.5
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
