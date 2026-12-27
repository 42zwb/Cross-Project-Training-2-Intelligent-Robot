"""Safety regression checks, with standalone sensor cases runnable without ROS."""
import importlib.util
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from fleet_control.health import lidar_motion_check, peer_motion_clear, planar_pose, scan_health


class SensorHealthTests(unittest.TestCase):
    def test_scan_health_retains_exact_count_and_nearest_distance(self):
        scan = SimpleNamespace(
            range_min=0.1, range_max=12.0, angle_min=-math.pi, angle_increment=0.01,
            ranges=[math.inf]*17 + [0.1, 0.9, 12.0, 0.09, 12.1, -math.inf, math.nan],
        )
        self.assertEqual(scan_health(scan), (True, 0.1))
        scan.ranges[0] = math.nan
        self.assertEqual(scan_health(scan), (False, 0.1))
        scan.ranges = [math.inf]*20
        self.assertEqual(scan_health(scan), (True, None))

    def test_pose_rejects_zero_or_overflowed_quaternion(self):
        rotation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0)
        transform = SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=0.),
                                    rotation=rotation)
        self.assertIsNone(planar_pose(transform))
        rotation.w = 1.0
        self.assertEqual(planar_pose(transform), (0., 0., 0.))
        rotation.z, rotation.w = 1.6e308, 1.6e308
        self.assertIsNone(planar_pose(transform))

    def test_lidar_does_not_treat_overflow_as_identity(self):
        transform = SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=0.),
                                    rotation=SimpleNamespace(x=0., y=0., z=1e200, w=0.))
        step = 2*math.pi/640
        scan = SimpleNamespace(range_min=0.1, range_max=12.0, angle_min=-math.pi,
                               angle_increment=step, ranges=[0.30]+[math.inf]*639)
        self.assertEqual(lidar_motion_check(scan, transform, 0.2, 0.18), (True, True))

    def test_nonfinite_peer_geometry_cannot_grant_clearance(self):
        args = ((0., 0.), 0., .2, 0.)
        self.assertTrue(peer_motion_clear(*args, [(2., 0., 0.)], .18, .2))
        self.assertFalse(peer_motion_clear(*args, [(math.nan, 0., 0.)], .18, .2))
        self.assertFalse(peer_motion_clear(*args, [(2., 0., math.nan)], .18, .2))


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'ROS 2 runtime required')
class GuardSafetyTests(unittest.TestCase):
    def test_local_guard_rejects_velocity_during_disabled_or_expired_authorization(self):
        from fleet_control.local_safety import LocalSafety

        guard = SimpleNamespace(session='s', name='robot1', boot='b1', auth_sequence=0,
                                authorization=None, command_data=None, estop=False)
        command = object()
        now = 10.0

        def authorize(sequence, enabled=True, frame='frame1'):
            LocalSafety.authorize(guard, SimpleNamespace(
                session_id='s', robot_id='robot1', boot_id='b1', sequence=sequence,
                request_id='request', mission_id='mission', resource='team_motion',
                frame_epoch=frame, enabled=enabled, estop=False, bootstrap=False))

        with patch('fleet_control.local_safety.time.monotonic', side_effect=lambda: now):
            LocalSafety.command(guard, command)
            self.assertIsNone(guard.command_data)
            authorize(1)
            LocalSafety.command(guard, command)
            now += .1
            authorize(2)
            self.assertEqual(guard.command_data, (10.0, command))
            authorize(3, enabled=False)
            LocalSafety.command(guard, command)
            authorize(4)
            self.assertIsNone(guard.command_data)
            now += .4
            LocalSafety.command(guard, command)
            self.assertEqual(guard.command_data, (now, command))
            now += .2
            authorize(5)
            self.assertIsNone(guard.command_data)
            now += .6
            LocalSafety.command(guard, command)
            self.assertIsNone(guard.command_data)
            authorize(6)
            LocalSafety.command(guard, command)
            authorize(7, frame='frame2')
            self.assertIsNone(guard.command_data)

    def test_central_guard_timer_runs_without_sim_clock_updates(self):
        import rclpy
        from fleet_control.safety import Safety

        called = []
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'guard.yaml'
            config.write_text('max_speed: 0.2\nrobot_radius: 0.18\nrobots:\n- name: robot1\n')
            rclpy.init(args=['--ros-args', '-p', f'config:={config}', '-p', 'use_sim_time:=true'],
                       domain_id=193)
            node = None
            try:
                with patch.object(Safety, 'tick', lambda _node: called.append(True)):
                    node = Safety()
                end = time.monotonic() + .5
                while not called and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
                self.assertEqual(node.get_clock().now().nanoseconds, 0)
                self.assertTrue(called)
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.try_shutdown()
