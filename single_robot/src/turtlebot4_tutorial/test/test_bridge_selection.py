import shlex
import subprocess

from launch import LaunchContext
from launch.descriptions import Executable
import pytest

from turtlebot4_tutorial import launch_support


def test_managed_bridge_replaces_only_bridge_and_keeps_ros_arguments(tmp_path, monkeypatch):
    context = LaunchContext()
    binary = tmp_path / 'a path' / 'lib/fleet_bridge/parameter_bridge'
    binary.parent.mkdir(parents=True)
    binary.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    binary.chmod(0o755)
    monkeypatch.setattr(launch_support, 'get_package_prefix',
                        lambda name: str(tmp_path / 'a path'))
    for action in launch_support.configure_bridges(context):
        action.execute(context)
    args = ['/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '--ros-args', '--params-file', '/tmp/quoted path', '-r', 'x:=$literal']
    bridge = Executable(cmd=['/vendor/parameter_bridge', *args])
    bridge.prepare(context, action=None)
    assert bridge.final_cmd[:4] == shlex.split(context.launch_configurations['launch-prefix'])
    assert subprocess.check_output(bridge.final_cmd, text=True).splitlines() == args
    other = Executable(cmd=['/vendor/other_parameter_bridge', 'a'])
    other.prepare(context, action=None)
    assert other.final_cmd == ['/vendor/other_parameter_bridge', 'a']


def test_missing_managed_bridge_falls_back_only_in_auto_mode(tmp_path, monkeypatch):
    context = LaunchContext()
    monkeypatch.setattr(launch_support, 'get_package_prefix', lambda name: str(tmp_path))
    for action in launch_support.configure_bridges(context):
        action.execute(context)
    assert 'launch-prefix' not in context.launch_configurations
    context.launch_configurations['bridge_backend'] = 'managed'
    with pytest.raises(RuntimeError, match='fleet_bridge'):
        launch_support.configure_bridges(context)
    context.launch_configurations['bridge_backend'] = 'system'
    assert not launch_support.configure_bridges(context)
