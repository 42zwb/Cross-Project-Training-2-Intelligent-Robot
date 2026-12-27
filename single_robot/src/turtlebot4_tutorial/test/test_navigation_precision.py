from types import SimpleNamespace

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from rclpy.task import Future

from turtlebot4_tutorial import initial_pose_publisher, nav_action_demo, nav_commander_demo


@pytest.mark.parametrize('nomotion_available', [False, True])
def test_startup_rejects_old_amcl_poses_and_waits_for_live_tf(monkeypatch, nomotion_available):
    wall_time = 0.0
    base_transform_available = False
    seed_times_ns = []
    nomotion_requests_ns = []
    latest_scan_ns = 0

    def now_ns():
        return 10_000_000_000 + round(wall_time * 1_000_000_000)

    def spin_once(node, timeout_sec):
        nonlocal wall_time, base_transform_available, latest_scan_ns
        wall_time += timeout_sec
        if wall_time >= 1.3:
            base_transform_available = True
        if not seed_times_ns:
            latest_scan_ns = now_ns() - 20_000_000
        else:
            elapsed_ns = now_ns() - seed_times_ns[0]
            if elapsed_ns < 150_000_000:
                return
            if elapsed_ns < 250_000_000:
                latest_scan_ns = seed_times_ns[0] - 1
            elif elapsed_ns < 350_000_000:
                latest_scan_ns = seed_times_ns[0]
            elif nomotion_available and not nomotion_requests_ns:
                return
            elif elapsed_ns < 600_000_000:
                return
            else:
                latest_scan_ns = now_ns()
        update = initial_pose_publisher.make_initial_pose(0.0, 0.0, 0.0)
        sec, nanosec = divmod(latest_scan_ns, 1_000_000_000)
        update.header.stamp.sec = sec
        update.header.stamp.nanosec = nanosec
        node.on_pose(update)

    def connect_subscription(_type, _topic, callback, _qos):
        node.on_pose = callback

    def get_lifecycle_state(_request):
        label = 'inactive' if wall_time < 0.5 else 'active'
        future = Future()
        future.set_result(SimpleNamespace(current_state=SimpleNamespace(label=label)))
        return future

    def connect_client(_service, name):
        if name == 'request_nomotion_update':
            return SimpleNamespace(
                service_is_ready=lambda: nomotion_available,
                call_async=lambda _request: nomotion_requests_ns.append(now_ns()))
        assert name == 'amcl/get_state'
        return SimpleNamespace(service_is_ready=lambda: True, call_async=get_lifecycle_state)

    def fresh_transform(_buffer, frame, _now):
        if frame == 'map':
            assert seed_times_ns and latest_scan_ns > seed_times_ns[0]
            if not base_transform_available:
                return None
        transform = TransformStamped()
        transform_ns = now_ns() - 100_000_000 if frame == 'odom' else now_ns()
        sec, nanosec = divmod(transform_ns, 1_000_000_000)
        transform.header.stamp.sec = sec
        transform.header.stamp.nanosec = nanosec
        return transform

    def capture_seed(message):
        seed_ns = now_ns()
        stamp_ns = initial_pose_publisher.stamp_nanoseconds(message.header.stamp)
        assert stamp_ns == seed_ns - 100_000_000
        seed_times_ns.append(seed_ns)

    node = SimpleNamespace(
        create_subscription=connect_subscription,
        create_client=connect_client,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now_ns())),
    )
    publisher = SimpleNamespace(
        get_subscription_count=lambda: 1, publish=capture_seed)
    monkeypatch.setattr(initial_pose_publisher.time, 'monotonic', lambda: wall_time)
    monkeypatch.setattr(initial_pose_publisher, 'Buffer', object)
    monkeypatch.setattr(initial_pose_publisher, 'TransformListener', lambda *_args: object())
    monkeypatch.setattr(initial_pose_publisher, 'fresh_base_transform', fresh_transform)
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(rclpy, 'spin_once', spin_once)

    pose = (0.0, 0.0, 0.0)
    message = initial_pose_publisher.make_initial_pose(*pose)
    assert initial_pose_publisher.wait_for_initial_pose(node, publisher, message, pose, 2.0)
    assert len(seed_times_ns) == 1
    assert 10_500_000_000 <= seed_times_ns[0] < 10_900_000_000
    assert len(nomotion_requests_ns) == int(nomotion_available)
    if nomotion_requests_ns:
        assert nomotion_requests_ns[0] >= seed_times_ns[0] + 500_000_000
    assert base_transform_available


def test_matching_amcl_pose_must_be_strictly_newer_than_the_seed():
    pose = (0.0, 0.0, 0.0)
    update = initial_pose_publisher.make_initial_pose(*pose)
    update.header.stamp.sec = 10
    now_ns = 10_100_000_000
    assert not initial_pose_publisher.matches_initial_pose(update, *pose, 0, now_ns)
    assert not initial_pose_publisher.matches_initial_pose(update, *pose, 10_000_000_000, now_ns)
    update.header.stamp.nanosec = 1
    assert initial_pose_publisher.matches_initial_pose(update, *pose, 10_000_000_000, now_ns)


def test_startup_rejects_stale_or_invalid_base_transform():
    transform = TransformStamped()
    transform.header.stamp.sec = 10
    transform.transform.rotation.w = 1.0
    buffer = SimpleNamespace(lookup_transform=lambda *_args: transform)
    assert initial_pose_publisher.fresh_base_transform(buffer, 'map', 10_100_000_000) is transform
    assert initial_pose_publisher.fresh_base_transform(buffer, 'map', 10_900_000_000) is None
    transform.transform.translation.x = float('nan')
    assert initial_pose_publisher.fresh_base_transform(buffer, 'map', 10_100_000_000) is None


def test_action_response_failure_does_not_confirm_cancellation():
    warnings = []
    node = SimpleNamespace(
        goal_future=Future(), goal_handle=None, goal_rejected=False, done=True,
        get_logger=lambda: SimpleNamespace(error=warnings.append))
    assert not nav_action_demo.NavigateActionDemo.cancel(node)
    assert warnings


def test_commander_cancel_accepts_terminal_result_when_cancel_and_success_race(monkeypatch):
    cancel = Future()
    terminal = Future()
    navigator = SimpleNamespace(
        goal_handle=SimpleNamespace(cancel_goal_async=lambda: cancel), result_future=terminal)

    def receive_responses(_node, future, timeout_sec):
        assert future is cancel
        cancel.set_result(SimpleNamespace(goals_canceling=[]))
        terminal.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))

    monkeypatch.setattr(rclpy, 'spin_until_future_complete', receive_responses)
    assert nav_commander_demo.cancel_task(navigator)
