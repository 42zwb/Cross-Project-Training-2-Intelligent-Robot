from types import SimpleNamespace

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from rclpy.task import Future

from turtlebot4_tutorial import initial_pose_publisher, nav_action_demo, nav_commander_demo


def test_startup_seeds_active_amcl_once_and_waits_for_live_base_transform(monkeypatch):
    wall_time = 0.0
    base_transform_available = False
    seed_times = []

    def now_ns():
        return 10_000_000_000 + round(wall_time * 1_000_000_000)

    def spin_once(node, timeout_sec):
        nonlocal wall_time, base_transform_available
        wall_time += timeout_sec
        if seed_times and wall_time >= 1.0:
            update = initial_pose_publisher.make_initial_pose(0.0, 0.0, 0.0)
            update.header.stamp.sec = 10
            update.header.stamp.nanosec = 900_000_000
            node.on_pose(update)
        if wall_time >= 1.3:
            base_transform_available = True

    def connect_subscription(_type, _topic, callback, _qos):
        node.on_pose = callback

    def get_lifecycle_state(_request):
        label = 'inactive' if wall_time < 0.5 else 'active'
        future = Future()
        future.set_result(SimpleNamespace(current_state=SimpleNamespace(label=label)))
        return future

    def fresh_transform(_buffer, frame, _now):
        if frame == 'map' and not base_transform_available:
            return None
        transform = TransformStamped()
        sec, nanosec = divmod(now_ns(), 1_000_000_000)
        transform.header.stamp.sec = sec
        transform.header.stamp.nanosec = nanosec
        return transform

    node = SimpleNamespace(
        create_subscription=connect_subscription,
        create_client=lambda *_args: SimpleNamespace(
            service_is_ready=lambda: True, call_async=get_lifecycle_state),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now_ns())),
    )
    publisher = SimpleNamespace(
        get_subscription_count=lambda: 1, publish=lambda _message: seed_times.append(wall_time))
    monkeypatch.setattr(initial_pose_publisher.time, 'monotonic', lambda: wall_time)
    monkeypatch.setattr(initial_pose_publisher, 'Buffer', object)
    monkeypatch.setattr(initial_pose_publisher, 'TransformListener', lambda *_args: object())
    monkeypatch.setattr(initial_pose_publisher, 'fresh_base_transform', fresh_transform)
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(rclpy, 'spin_once', spin_once)

    pose = (0.0, 0.0, 0.0)
    message = initial_pose_publisher.make_initial_pose(*pose)
    assert initial_pose_publisher.wait_for_initial_pose(node, publisher, message, pose, 2.0)
    assert len(seed_times) == 1
    assert 0.5 <= seed_times[0] < 0.9
    assert base_transform_available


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
