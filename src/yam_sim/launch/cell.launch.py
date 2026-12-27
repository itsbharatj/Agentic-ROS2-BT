"""Everything: Gazebo, robot, controllers, bridge, scene reset, ground truth, move_group and the skills."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, name, *args):
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments={a: LaunchConfiguration(a) for a in args}.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('recordings_dir', default_value='recordings', description='folder of recorded segments'),
        DeclareLaunchArgument('scene_cam', default_value='true', description='render the angled video camera'),
        DeclareLaunchArgument('stress', default_value='false', description='8 cubes and 2 boxes'),
        DeclareLaunchArgument('safety_stop', default_value='false', description='the skill server stops during an intrusion'),
        include('yam_sim', 'sim.launch.py', 'scene_cam', 'stress'),
        include('yam_skills', 'skills.launch.py', 'recordings_dir', 'stress', 'safety_stop'),
    ])
