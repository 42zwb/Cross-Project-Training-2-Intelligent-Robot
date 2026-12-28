"""Launch support for simulation bridges, RViz and map loading."""

import os
from pathlib import Path
import shlex
import shutil

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError)
from launch.actions import LogInfo, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from .common import normalize_namespace
from .map_tools import validate_map


def configure_bridges(context):
    """Scope the managed bridge to the simulator, including nested vendor launches."""
    backend = LaunchConfiguration('bridge_backend', default='auto').perform(context)
    if backend == 'system':
        return []
    if context.launch_configurations.get('launch-prefix'):
        if backend == 'managed':
            raise ValueError('自定义 launch-prefix 与 managed 桥接不能同时启用')
        return [LogInfo(msg='已保留自定义 launch-prefix，使用系统桥接')]
    try:
        binary = Path(get_package_prefix('fleet_bridge')) / 'lib/fleet_bridge/parameter_bridge'
    except PackageNotFoundError:
        binary = None
    if not binary or not binary.is_file() or not os.access(binary, os.X_OK):
        if backend == 'managed':
            raise RuntimeError('请在单车工作区构建 fleet_bridge 并重新加载 env.sh')
        return [LogInfo(msg='未找到 fleet_bridge，使用系统桥接')]
    # Launch adds the original executable after the prefix. Drop just that argument,
    # preserve the ROS argv verbatim and exec in place so signals reach the bridge.
    prefix = shlex.join(['/bin/sh', '-c', 'shift && exec "$0" "$@"', str(binary)])
    return [
        LogInfo(msg=f'使用工作区桥接 {binary}'),
        SetLaunchConfiguration('launch-prefix-filter', '^parameter_bridge$'),
        SetLaunchConfiguration('launch-prefix', prefix),
    ]


def rendering_environment(context):
    """Use CPU rendering only for GUI processes, leaving sensors accelerated."""
    if LaunchConfiguration('software_rendering').perform(context) == 'true':
        return {'LIBGL_ALWAYS_SOFTWARE': '1', 'LP_NUM_THREADS': '2'}
    return {'LIBGL_ALWAYS_SOFTWARE': '0'}


def make_rviz(context, mode='mapping'):
    """Create a namespaced RViz process only when requested."""
    if LaunchConfiguration('rviz').perform(context) != 'true':
        return []
    namespace = normalize_namespace(LaunchConfiguration('namespace').perform(context))
    package = Path(get_package_share_directory('turtlebot4_tutorial'))
    folder = Path.home() / '.ros/turtlebot4_tutorial' / (namespace or 'default')
    folder.mkdir(parents=True, exist_ok=True)
    config = folder / f'{mode}-v2.rviz'
    if not config.exists():
        shutil.copy2(package / 'config' / f'{mode}.rviz', config)
    return [Node(
        package='rviz2', executable='rviz2', output='screen', namespace=namespace,
        arguments=['-d', str(config)],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        additional_env=rendering_environment(context),
    )]


def check_navigation_map(context):
    """Fail before localization starts if the saved map is unsafe or missing."""
    validate_map(LaunchConfiguration('map').perform(context))
    return []
