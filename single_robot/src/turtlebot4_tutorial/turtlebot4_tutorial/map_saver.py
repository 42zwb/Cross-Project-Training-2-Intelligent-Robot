"""Save maps with thresholds that preserve canonical unknown pixels."""

import argparse
import fcntl
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix

from .common import parse_cli_args
from .map_tools import FREE_THRESHOLD, validate_map


def publish_map(staged, output):
    """Publish the checked pair under its requested names and roll back on error."""
    image = output.with_name(output.name + '.pgm')
    metadata = output.with_name(output.name + '.yaml')
    staged_image = staged.with_name(image.name)
    staged_metadata = staged.with_name(metadata.name)
    previous_image = staged.parent / '.previous-image'
    # The directory lock serializes writers without leaving a lock file beside maps.
    directory = os.open(output.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        had_image = image.exists() or image.is_symlink()
        if had_image:
            shutil.copy2(image, previous_image, follow_symlinks=False)
        staged_image.replace(image)
        try:
            staged_metadata.replace(metadata)
        except OSError:
            if had_image:
                previous_image.replace(image)
            else:
                image.unlink()
            raise
    finally:
        os.close(directory)


def main():
    parser = argparse.ArgumentParser(description='保存可正确重新加载的 PGM/YAML 地图')
    parser.add_argument('output', help='输出文件前缀，例如 ~/maps/my_map')
    parser.add_argument('--topic', default='map')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parse_cli_args(parser)
    if not 0.0 < args.timeout < float('inf'):
        parser.error('timeout 必须是大于 0 的有限数值')
    output = Path(args.output).expanduser().resolve()
    executable = Path(get_package_prefix('nav2_map_server')) / 'lib/nav2_map_server/map_saver_cli'
    ros_args = (sys.argv[sys.argv.index('--ros-args'):]
                if '--ros-args' in sys.argv else ['--ros-args'])
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix='.map-save-', dir=output.parent) as directory:
            staged = Path(directory) / output.name
            command = [
                str(executable), '-t', args.topic, '-f', str(staged),
                '--free', str(FREE_THRESHOLD), '--occ', '0.65', '--fmt', 'pgm',
                '--mode', 'trinary', *ros_args, '-p', f'save_map_timeout:={args.timeout}',
            ]
            result = subprocess.run(command, check=False, timeout=args.timeout + 15.0)
            if result.returncode:
                return result.returncode
            validate_map(staged.with_name(staged.name + '.yaml'),
                         expected_image_name=staged.name + '.pgm')
            publish_map(staged, output)
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        print(f'地图保存失败: {error}', file=sys.stderr)
        return 1
    return 0
