import argparse
import math
from pathlib import Path
import subprocess
from types import SimpleNamespace

from nav_msgs.msg import Odometry
from PIL import Image
import pytest
import rclpy
from sensor_msgs.msg import LaserScan
import yaml

from turtlebot4_tutorial import map_saver, mapping_patrol
from turtlebot4_tutorial.map_tools import validate_map


def test_turn_tracks_slip_across_wrap_without_double_counting_repeated_tf():
    turn = mapping_patrol.TurnProgress()
    assert turn.update(3.10, (1, 3.10)) == 0
    assert turn.update(3.13, (1, 3.10)) == pytest.approx(0.03)
    assert turn.update(3.2 - math.tau, (100000001, 3.19 - math.tau)) == pytest.approx(0.09)
    assert turn.update(3.3 - math.tau, None) == pytest.approx(0.19)
    assert turn.update(3.4 - math.tau, (300000001, -1.0)) == pytest.approx(0.29)


def test_turn_rejects_jump_clock_reset_and_caps_false_correction():
    turn = mapping_patrol.TurnProgress()
    turn.update(0.0, (10, 0.0))
    assert turn.update(-0.1, (100000010, 1.0)) == pytest.approx(-0.1)
    assert turn.update(-0.2, (10, 1.0)) == pytest.approx(-0.2)
    assert turn.update(-0.3, (100000010, 1.0)) == pytest.approx(-0.255)
    assert turn.update(-0.4, (900000010, 1.0)) == pytest.approx(-0.355)


def test_turn_without_slam_keeps_full_odom_revolution():
    turn = mapping_patrol.TurnProgress()
    for step in range(65):
        yaw = math.remainder(math.tau * step / 64, math.tau)
        assert turn.update(yaw, None) == pytest.approx(math.tau * step / 64)


@pytest.fixture
def patrol():
    rclpy.init()
    node = mapping_patrol.MappingPatrol()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_default_patrol_keeps_full_turn_and_four_sides(patrol, monkeypatch):
    segments = []
    monkeypatch.setattr(patrol, 'run_segment', lambda *segment: segments.append(segment))
    patrol.run()

    assert segments == [(0.0, 0.50, 4.0 * math.pi)] + [
        (0.15, 0.0, 6.0), (0.0, 0.50, math.pi),
    ] * 4


def test_patrol_services_pending_sensor_callbacks_between_commands(patrol, monkeypatch):
    clock = [0.0]
    commands = []
    monkeypatch.setattr(mapping_patrol, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(patrol, 'publisher', SimpleNamespace(publish=commands.append))

    scan = LaserScan()
    scan.angle_increment = 0.1
    scan.range_min = 0.1
    scan.range_max = 12.0
    scan.ranges = [1.0]
    patrol.on_scan(scan)
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    patrol.on_odom(odom)

    callbacks = []

    def spin_once(node, *, timeout_sec):
        assert node is patrol
        clock[0] += min(timeout_sec, 0.02)
        callbacks.append(clock[0])
        if len(callbacks) == 4:
            odom.pose.pose.position.x = 0.04
            patrol.on_odom(odom)

    monkeypatch.setattr(rclpy, 'spin_once', spin_once)
    patrol.run_segment(0.15, 0.0, 0.2)

    assert len(callbacks) >= 4
    assert [command.linear.x for command in commands] == [0.15, 0.0]


def test_invalid_odometry_clears_recent_valid_pose(patrol):
    odom = Odometry()
    odom.pose.pose.orientation.z = 2.0
    odom.pose.pose.orientation.w = 2.0
    patrol.on_odom(odom)
    assert patrol.odom_pose[2] == pytest.approx(math.pi / 2.0)
    odom.pose.pose.orientation.z = 0.0
    odom.pose.pose.orientation.w = 0.0
    patrol.on_odom(odom)
    assert patrol.odom_pose is None
    assert patrol.last_odom is None


def test_no_rotation_on_laser_dropout_even_with_healthy_odometry(patrol, monkeypatch):
    clock = [0.0]
    commands = []
    monkeypatch.setattr(mapping_patrol, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(patrol, 'publisher', SimpleNamespace(publish=commands.append))
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    patrol.on_odom(odom)

    def spin_once(node, *, timeout_sec):
        clock[0] += timeout_sec
        node.on_odom(odom)

    monkeypatch.setattr(rclpy, 'spin_once', spin_once)
    with pytest.raises(RuntimeError, match='雷达'):
        patrol.run_segment(0.0, 0.5, math.pi)
    assert commands and all(c.angular.z == c.linear.x == 0.0 for c in commands)


def test_patrol_checks_capture_time_and_rebuilds_changed_front_sector(patrol):
    scan = LaserScan()
    scan.range_min, scan.range_max = 0.1, 12.0
    scan.angle_min, scan.angle_increment = 0.0, math.tau / 40
    scan.ranges = [2.0] * 39 + [0.2]
    patrol.on_scan(scan)
    assert patrol.scan_is_fresh(turning=True)
    assert patrol.nearest_front == pytest.approx(0.2)
    scan.angle_min = -math.pi
    patrol.on_scan(scan)
    assert patrol.nearest_front == pytest.approx(2.0)
    scan.header.frame_id = 'laser'
    scan.header.stamp.sec = 1
    patrol.on_scan(scan)
    assert not patrol.scan_is_fresh()
    assert not patrol.scan_is_fresh(turning=True)


def write_map(prefix, pixel, **metadata):
    image = prefix.with_name(prefix.name + '.pgm')
    Image.new('L', (2, 2), pixel).save(image)
    path = prefix.with_name(prefix.name + '.yaml')
    path.write_text(yaml.safe_dump({
        'image': image.name, 'mode': 'trinary', 'resolution': 0.05,
        'origin': [0, 0, 0], 'negate': 0, 'free_thresh': 0.196,
        'occupied_thresh': 0.65, **metadata,
    }), encoding='utf-8')
    return path, image


@pytest.mark.parametrize('failure', ['cli', 'timeout', 'invalid_metadata'])
def test_map_saver_preserves_existing_pair_on_stage_failure(tmp_path, monkeypatch, failure):
    prefix = tmp_path / 'warehouse.1'
    path, image = write_map(prefix, 0)
    previous = path.read_bytes(), image.read_bytes()
    monkeypatch.setattr(map_saver, 'parse_cli_args', lambda parser: argparse.Namespace(
        output=str(prefix), topic='map', timeout=0.1))
    monkeypatch.setattr(map_saver, 'get_package_prefix', lambda package: str(tmp_path))

    def save(command, *, check, timeout):
        staged = Path(command[command.index('-f') + 1])
        assert staged.parent.parent == tmp_path
        write_map(staged, 205, free_thresh=0.25)
        if failure == 'timeout':
            raise subprocess.TimeoutExpired(command, timeout)
        return subprocess.CompletedProcess(command, 3 if failure == 'cli' else 0)

    monkeypatch.setattr(subprocess, 'run', save)
    assert map_saver.main() == (3 if failure == 'cli' else 1)
    assert (path.read_bytes(), image.read_bytes()) == previous
    assert set(tmp_path.iterdir()) == {path, image}


def test_map_saver_rolls_back_if_metadata_cannot_be_published(tmp_path):
    prefix = tmp_path / 'warehouse'
    path, image = write_map(prefix, 0)
    previous = image.read_bytes()
    path.unlink()
    path.mkdir()
    directory = tmp_path / 'staging'
    directory.mkdir()
    staged = directory / prefix.name
    write_map(staged, 205)

    with pytest.raises(OSError):
        map_saver.publish_map(staged, prefix)
    assert image.read_bytes() == previous
    assert path.is_dir()


def test_map_saver_replaces_both_files_with_relative_image_reference(tmp_path):
    prefix = tmp_path / 'warehouse'
    path, image = write_map(prefix, 0)
    directory = tmp_path / 'staging'
    directory.mkdir()
    staged = directory / prefix.name
    next_path, next_image = write_map(staged, 205, origin=[1, 2, 0])
    expected = next_path.read_bytes(), next_image.read_bytes()

    map_saver.publish_map(staged, prefix)
    assert (path.read_bytes(), image.read_bytes()) == expected
    validate_map(path, expected_image_name=image.name)


def test_map_validation_rejects_scalar_origin_and_quoted_zero_cannot_hide_unknown(tmp_path):
    path, _ = write_map(tmp_path / 'map', 205, origin='000')
    with pytest.raises(ValueError, match='origin'):
        validate_map(path)
    path, _ = write_map(tmp_path / 'map', 205, negate='0', free_thresh=0.25)
    with pytest.raises(ValueError, match='未知'):
        validate_map(path)


def test_map_validation_decodes_scale_images(tmp_path):
    path, image = write_map(tmp_path / 'map', 0, mode='scale')
    image.write_bytes(b'P5\n10 10\n255\n\x00')
    with pytest.raises(ValueError, match='无法解码'):
        validate_map(path)
