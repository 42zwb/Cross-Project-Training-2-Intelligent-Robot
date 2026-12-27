"""Regression tests for scan freshness, projection reuse and safety timeouts."""

import math

import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy, LaserScan
from std_srvs.srv import SetBool

from turtlebot4_tutorial import collision_monitor
from turtlebot4_tutorial.joystick_control import JoystickControl
from turtlebot4_tutorial.keyboard_control import KeyboardControl
from turtlebot4_tutorial.velocity_arbiter import VelocityArbiter


@pytest.fixture
def control_node():
    """Create nodes with recording publishers and close the ROS context."""
    rclpy.init()
    nodes = []

    def create(node_class):
        node = node_class()
        nodes.append(node)
        messages = []
        node.publisher = type('Recorder', (), {'publish': staticmethod(messages.append)})()
        return node, messages

    yield create
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def make_scan(node, offset_seconds=0):
    """Return a full-clear scan, with optional timestamp offset."""
    scan = LaserScan()
    scan.header.frame_id = 'base_link'
    now = node.get_clock().now().nanoseconds
    sec, nanosec = divmod(now + offset_seconds * 1_000_000_000, 1_000_000_000)
    scan.header.stamp.sec = sec
    scan.header.stamp.nanosec = nanosec
    scan.angle_min = -math.pi
    scan.angle_increment = 2.0 * math.pi / 720.0
    scan.range_min = 0.1
    scan.range_max = 10.0
    scan.ranges = [2.0] * 720
    return scan


def forward():
    """Return a finite forward velocity command."""
    command = Twist()
    command.linear.x = 0.2
    return command


@pytest.mark.parametrize('offset_seconds', [-3, 3])
def test_collision_checks_scan_stamp_and_receipt_time(control_node, offset_seconds):
    """A newly delivered scan still needs a current source timestamp."""
    node, messages = control_node(collision_monitor.CollisionMonitor)
    node.on_scan(make_scan(node))
    node.on_command(forward())
    assert messages[-1].linear.x == 0.2
    node.on_scan(make_scan(node, offset_seconds))
    node.on_command(forward())
    assert messages[-1] == Twist()


@pytest.mark.parametrize('vector,axis', [
    ('linear', 'y'), ('linear', 'z'), ('angular', 'x'), ('angular', 'y'),
])
def test_collision_rejects_unsupported_axes(control_node, vector, axis):
    """Unsupported finite components must not bypass the collision check."""
    node, messages = control_node(collision_monitor.CollisionMonitor)
    node.on_scan(make_scan(node))
    command = forward()
    setattr(getattr(command, vector), axis, 0.3)
    node.on_command(command)
    assert messages[-1] == Twist()


def test_collision_reuses_only_current_geometry(control_node, monkeypatch):
    """Reproject when either the latest scan or its transform changes."""
    node, messages = control_node(collision_monitor.CollisionMonitor)
    project = collision_monitor.scan_geometry
    projections = []

    def record_projection(scan, transform):
        projections.append(scan)
        return project(scan, transform)

    transform = collision_monitor.identity_transform('base_link')
    monkeypatch.setattr(collision_monitor, 'scan_geometry', record_projection)
    monkeypatch.setattr(node, '_scan_transform', lambda scan: transform)
    scan = make_scan(node)
    node.on_scan(scan)
    node.on_command(Twist())
    assert projections == []
    node.on_command(forward())
    node.on_command(forward())
    assert len(projections) == 1
    assert messages[-1].linear.x == 0.2

    transform.transform.translation.x = -1.8
    node.on_command(forward())
    assert len(projections) == 2
    assert messages[-1] == Twist()

    node.on_scan(make_scan(node))
    node.on_command(forward())
    assert len(projections) == 3


def prepare_arbiter(node):
    """Provide fresh sensors with localization requirements disabled."""
    results = node.set_parameters([
        Parameter('require_odom_tf', value=False),
        Parameter('require_nav_localization', value=False),
    ])
    assert all(result.successful for result in results)
    node.on_scan(make_scan(node))
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.pose.pose.orientation.w = 1.0
    node.on_odom(odom)
    return odom


@pytest.mark.parametrize('parameter', ['command_timeout', 'scan_timeout', 'odom_timeout'])
def test_arbiter_rejects_infinite_watchdog(control_node, parameter):
    """An infinite watchdog interval must not permit motion."""
    node, messages = control_node(VelocityArbiter)
    prepare_arbiter(node)
    node.on_command('teleop', forward())
    node.tick()
    assert messages[-1].linear.x == 0.2
    assert node.set_parameters([Parameter(parameter, value=math.inf)])[0].successful
    node.tick()
    assert messages[-1] == Twist()


def test_arbiter_rejects_nonfinite_odometry_and_ignores_latched_input(control_node):
    """Bad pose data and commands received during e-stop cannot drive the robot."""
    node, messages = control_node(VelocityArbiter)
    odom = prepare_arbiter(node)
    node.on_command('teleop', forward())
    node.tick()
    assert messages[-1].linear.x == 0.2
    odom.pose.pose.orientation.z = math.nan
    node.on_odom(odom)
    node.tick()
    assert messages[-1] == Twist()

    prepare_arbiter(node)
    node.on_set_estop(SetBool.Request(data=True), SetBool.Response())
    node.on_command('teleop', forward())
    assert not node.commands
    node.on_set_estop(SetBool.Request(data=False), SetBool.Response())
    node.tick()
    assert messages[-1] == Twist()


@pytest.mark.parametrize('node_class,parameter,key_method,watchdog_method,event', [
    (KeyboardControl, 'key_timeout', 'publish_key', 'publish_current', 'w'),
    (JoystickControl, 'joy_timeout', 'on_joy', 'stop_if_stale', Joy(axes=[0.0, 0.8])),
])
def test_teleop_fails_closed_on_infinite_timeout(
    control_node, node_class, parameter, key_method, watchdog_method, event,
):
    """Invalid watchdogs stop both previously active and newly received commands."""
    node, messages = control_node(node_class)
    send = getattr(node, key_method)
    send(event)
    assert messages[-1].linear.x > 0.0
    assert node.set_parameters([Parameter(parameter, value=math.inf)])[0].successful
    getattr(node, watchdog_method)()
    assert messages[-1] == Twist()
    send(event)
    assert messages[-1] == Twist()
