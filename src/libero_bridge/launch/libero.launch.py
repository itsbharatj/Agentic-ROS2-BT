"""The LIBERO cell and the unchanged tree executor. LIBERO runs in its own Python, given by sim_python and libero_root."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = dict(recordings_dir='recordings_libero', libero_root=os.environ.get('LIBERO_ROOT', ''),
                sim_python=os.environ.get('LIBERO_PYTHON', '/root/micromamba/envs/libero/bin/python'),
                sim_script=get_package_share_directory('libero_bridge') + '/sim/libero_sim.py',
                suite='libero_object', env_class='', assets='')  # empty = LIBERO's own
    executor = os.path.join(get_package_share_directory('bt_executor'), 'launch', 'bt_executor.launch.py')
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] +
        [Node(package='libero_bridge', executable='bridge', output='screen', parameters=[{k: LaunchConfiguration(k) for k in args}]),
         IncludeLaunchDescription(PythonLaunchDescriptionSource(executor))])
