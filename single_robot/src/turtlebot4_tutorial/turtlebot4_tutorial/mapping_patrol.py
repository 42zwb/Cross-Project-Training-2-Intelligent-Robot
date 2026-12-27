#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .motion_safety import scan_is_current, scan_is_valid
from .pose_feedback import fresh_base_transform, stamp_nanoseconds


class TurnProgress:
    """Unwrap wheel yaw and correct slip between consecutive usable SLAM poses."""

    def __init__(self):
        self.last_yaw = None
        self.anchor = None
        self.wheel = 0.0
        self.correction = 0.0

    def update(self, yaw, map_sample):
        if self.last_yaw is not None:
            self.wheel += math.remainder(yaw - self.last_yaw, math.tau)
        self.last_yaw = yaw
        if map_sample is None:
            self.anchor = None
        else:
            stamp, heading = map_sample
            if self.anchor is not None:
                prev_stamp, prev_heading, prev_wheel = self.anchor
                if stamp == prev_stamp:
                    return self.wheel + self.correction
                delta = math.remainder(heading - prev_heading, math.tau)
                slip = delta - (self.wheel - prev_wheel)
                # A loop closure or a clock reset must not count as physical rotation.
                if 0 < stamp - prev_stamp <= 500_000_000 and abs(slip) <= 0.12:
                    limit = 0.15 * abs(self.wheel)
                    self.correction = min(limit, max(-limit, self.correction + slip))
            self.anchor = stamp, heading, self.wheel
        return self.wheel + self.correction


class MappingPatrol(Node):
    """Run a conservative scan/drive sequence for tutorial map generation."""

    def __init__(self):
        super().__init__('mapping_patrol')
        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('scan_timeout', 1.0)
        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.50)
        self.declare_parameter('side_length', 0.90)
        self.declare_parameter('turn_angle', math.pi / 2.0)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, 'odom', self.on_odom, 1)
        self.nearest_front = math.inf
        self.has_front_measurement = False
        self.valid_turn_scan = False
        self.scan_header = None
        self.scan_layout = None
        self.last_scan = None
        self.odom_pose = None
        self.last_odom = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def map_heading(self):
        transform = fresh_base_transform(
            self.tf_buffer, 'map', self.get_clock().now().nanoseconds)
        if transform is None:
            return None
        q = transform.transform.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        return stamp_nanoseconds(transform.header.stamp), yaw

    def on_odom(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        norm = math.hypot(orientation.x, orientation.y, orientation.z, orientation.w)
        if (not math.isfinite(norm) or norm == 0.0
                or not all(math.isfinite(value) for value in (position.x, position.y))):
            self.odom_pose = None
            self.last_odom = None
            return
        x = orientation.x / norm
        y = orientation.y / norm
        z = orientation.z / norm
        w = orientation.w / norm
        yaw = math.atan2(
            2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        self.odom_pose = (position.x, position.y, yaw)
        self.last_odom = time.monotonic()

    def on_scan(self, scan):
        self.scan_header = scan.header
        self.valid_turn_scan = scan_is_valid(scan)
        layout = len(scan.ranges), scan.angle_min, scan.angle_increment
        if layout != self.scan_layout:
            self.scan_layout = layout
            self.front_indices = ()
            if (0 < layout[0] <= 100_000 and math.isfinite(scan.angle_min)
                    and 0.0 < abs(scan.angle_increment) <= math.tau):
                self.front_indices = tuple(
                    i for i in range(layout[0])
                    if abs(math.remainder(scan.angle_min + i * scan.angle_increment,
                                          math.tau)) < 0.35)
        self.nearest_front = min((
            distance for index in self.front_indices
            if math.isfinite(distance := scan.ranges[index])
            and scan.range_min <= distance <= scan.range_max
        ), default=math.inf)
        self.has_front_measurement = (math.isfinite(self.nearest_front)
                                      and 0.0 <= scan.range_min < scan.range_max < math.inf)
        self.last_scan = time.monotonic()

    def scan_is_fresh(self, *, turning=False):
        timeout = float(self.get_parameter('scan_timeout').value)
        valid = self.valid_turn_scan if turning else self.has_front_measurement
        return valid and scan_is_current(
            self.scan_header, self.last_scan, time.monotonic(),
            self.get_clock().now().nanoseconds, timeout)

    def run_segment(self, linear, angular, duration):
        target_distance = abs(linear) * duration
        target_turn = abs(angular) * duration
        if target_distance == 0.0 and target_turn == 0.0:
            return
        max_duration = max(30.0, duration * 20.0)
        if not all(math.isfinite(value) for value in (target_distance, target_turn, max_duration)):
            raise ValueError('建图动作的距离、角度和限时必须是有限数值')
        started_at = time.monotonic()
        deadline = started_at + max_duration
        next_cycle = started_at
        start_pose = None
        progress = TurnProgress()
        turned = 0.0
        blocked_since = None
        try:
            while rclpy.ok():
                now = time.monotonic()
                if now < next_cycle:
                    # Each spin processes at most one callback. Service sensors
                    # throughout the interval between velocity commands.
                    rclpy.spin_once(self, timeout_sec=next_cycle - now)
                    continue
                next_cycle = now + 0.1
                if now > deadline:
                    raise RuntimeError('里程计未在限时内达到建图动作目标，已停车。')
                if self.last_odom is None or now - self.last_odom > 2.0:
                    self.publisher.publish(Twist())
                    if now - started_at > 5.0:
                        raise RuntimeError('里程计无数据或已超时，建图巡航已停车。')
                    continue
                x, y, yaw = self.odom_pose
                if start_pose is None:
                    start_pose = self.odom_pose
                if target_distance > 0.0:
                    dx = x - start_pose[0]
                    dy = y - start_pose[1]
                    direction = math.copysign(1.0, linear)
                    forward = direction * (
                        dx * math.cos(start_pose[2])
                        + dy * math.sin(start_pose[2]))
                    if forward >= target_distance:
                        break
                elif target_turn > 0.0:
                    turned = progress.update(yaw, self.map_heading()) * math.copysign(1.0, angular)
                    if turned >= target_turn:
                        break
                if (not self.scan_is_fresh(turning=linear == 0.0)
                        or (linear > 0.0 and not self.nearest_front > float(
                            self.get_parameter('stop_distance').value))):
                    if blocked_since is None:
                        blocked_since = now
                    self.publisher.publish(Twist())
                    if now - blocked_since > 3.0:
                        raise RuntimeError(
                            '雷达数据缺失或前方受阻超过 3 秒，建图巡航已停止。')
                    self.get_logger().warning(
                        '雷达无新数据或前方距离过近，暂停建图巡航。',
                        throttle_duration_sec=1.0)
                else:
                    blocked_since = None
                    command = Twist()
                    command.linear.x = linear
                    remaining_speed = max(0.12, 2.0 * (target_turn - turned))
                    command.angular.z = math.copysign(min(abs(angular), remaining_speed), angular)
                    self.publisher.publish(command)
            else:
                raise RuntimeError('ROS 已关闭，建图巡航未完成。')
        finally:
            if rclpy.ok():
                self.publisher.publish(Twist())

    def run(self):
        # 先转一周，再走边长约 0.9 m 的方形。转弯时以可用的 SLAM 朝向修正轮滑。
        linear = abs(float(self.get_parameter('linear_speed').value))
        angular = abs(float(self.get_parameter('angular_speed').value))
        side_length = abs(float(self.get_parameter('side_length').value))
        turn_angle = abs(float(self.get_parameter('turn_angle').value))
        if not all(math.isfinite(value) for value in (
                linear, angular, side_length, turn_angle)):
            raise ValueError('建图运动参数必须是有限数值')
        stop_distance = float(self.get_parameter('stop_distance').value)
        if not math.isfinite(stop_distance) or stop_distance < 0.0:
            raise ValueError('stop_distance 必须是非负的有限数值')
        if linear <= 0.0 or angular <= 0.0:
            raise ValueError('linear_speed 和 angular_speed 必须大于 0')
        segments = [(0.0, angular, 2.0 * math.pi / angular)]
        for _ in range(4):
            segments.extend([
                (linear, 0.0, side_length / linear),
                (0.0, angular, turn_angle / angular),
            ])
        for index, segment in enumerate(segments, start=1):
            self.get_logger().info(f'执行建图动作 {index}/{len(segments)}')
            self.run_segment(*segment)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MappingPatrol()
    success = True
    try:
        node.run()
    except KeyboardInterrupt:
        success = False
    except (ValueError, RuntimeError) as error:
        node.get_logger().error(str(error))
        success = False
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    return 0 if success else 1
