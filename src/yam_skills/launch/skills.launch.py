"""move_group (planning only) and the skill server."""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    desc = get_package_share_directory('yam_description')

    def cfg(name):
        with open(os.path.join(desc, 'config', name)) as f:
            return f.read() if name.endswith('.srdf') else yaml.safe_load(f)

    limits = cfg('joint_limits.yaml')
    limits.update(cfg('pilz_cartesian_limits.yaml'))
    moveit = {
        'robot_description': xacro.process_file(os.path.join(desc, 'urdf', 'yam.urdf.xacro')).toxml(),
        'robot_description_semantic': cfg('yam.srdf'),
        'robot_description_kinematics': cfg('kinematics.yaml'),
        'robot_description_planning': limits,
        'planning_pipelines': ['pilz_industrial_motion_planner', 'ompl'],
        'default_planning_pipeline': 'pilz_industrial_motion_planner',
        'pilz_industrial_motion_planner': cfg('pilz_planning.yaml'),
        'ompl': cfg('ompl_planning.yaml'),
        'allow_trajectory_execution': False,
        'publish_robot_description_semantic': True,
        'use_sim_time': True,
    }
    recordings = os.path.abspath(os.path.expanduser(LaunchConfiguration('recordings_dir').perform(context)))
    extra = {}
    if LaunchConfiguration('stress').perform(context).lower() == 'true':
        extra['initial_boxes'] = [0.28, 0.30, 0.0, 0.28, -0.27, 0.0]
    extra['safety_stop'] = LaunchConfiguration('safety_stop').perform(context).lower() == 'true'
    return [
        Node(package='moveit_ros_move_group', executable='move_group', output='log', parameters=[moveit]),
        Node(package='yam_skills', executable='skill_server', output='screen', parameters=[{'recordings_dir': recordings, **extra}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('recordings_dir', default_value='recordings', description='folder of recorded segments'),
        DeclareLaunchArgument('stress', default_value='false', description='cell with two boxes'),
        DeclareLaunchArgument('safety_stop', default_value='false', description='the skill server stops during an intrusion'),
        OpaqueFunction(function=setup),
    ])
