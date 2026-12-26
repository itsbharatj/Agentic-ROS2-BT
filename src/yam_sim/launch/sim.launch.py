"""Gazebo, robot, controllers and bridge only. cell.launch.py includes this."""
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def gz_library_path():
    """LD_LIBRARY_PATH for Gazebo, with the old abseil added if it is installed (scripts/install_abseil_compat.sh)."""
    here = os.path.realpath(get_package_share_directory('yam_sim'))   # <repo>/install/yam_sim/share/yam_sim
    repo = os.path.abspath(os.path.join(here, '..', '..', '..', '..'))
    lib = os.path.join(os.environ.get('YAM_ABSEIL_PREFIX', os.path.join(repo, '.deps', 'abseil')), 'lib')
    now = os.environ.get('LD_LIBRARY_PATH', '')
    return now + ':' + lib if os.path.isdir(lib) else now


def world_file(scene_cam):
    path = os.path.join(get_package_share_directory('yam_sim'), 'worlds', 'yam_cell.sdf')
    if scene_cam:
        return path
    head, rest = open(path).read().split('<!--scene_cam-->')
    out = os.path.join(tempfile.mkdtemp(prefix='yam_cell_'), 'yam_cell.sdf')
    with open(out, 'w') as f:
        f.write(head + rest.split('<!--/scene_cam-->')[1])
    return out


def setup(context):
    scene_cam = LaunchConfiguration('scene_cam').perform(context).lower() in ('true', '1', 'on')
    desc = get_package_share_directory('yam_description')
    urdf = xacro.process_file(os.path.join(desc, 'urdf', 'yam.urdf.xacro')).toxml()
    sim_time = {'use_sim_time': True}
    w = '/world/yam_cell'
    remaps = []
    bridge = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/overhead/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/overhead/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        f'{w}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
    ]
    # model poses feed the scorer and the reset check only; policies must not subscribe to them
    models = ['box', 'cube_red', 'cube_green', 'cube_blue', 'cube_yellow']
    for m in models:
        t = f'/model/{m}/pose' + ('_static' if m == 'box' else '')
        bridge.append(f'{t}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        remaps.append((t, '/sim/_poses'))
    if scene_cam:
        bridge.append('/scene_cam/image@sensor_msgs/msg/Image[gz.msgs.Image')
    spawn = Node(package='ros_gz_sim', executable='create', output='log',
                 arguments=['-world', 'yam_cell', '-name', 'yam', '-topic', 'robot_description'])
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                                  '--controller-manager-timeout', '60'])
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.path.dirname(desc) + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v', '1', world_file(scene_cam)], output='screen',
                       additional_env={'LD_LIBRARY_PATH': gz_library_path()}, on_exit=Shutdown()),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf}, sim_time]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log', arguments=bridge,
             remappings=remaps, parameters=[sim_time]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
        Node(package='yam_sim', executable='scene_manager.py', output='screen', parameters=[sim_time]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene_cam', default_value='true', description='render the angled video camera'),
        OpaqueFunction(function=setup),
    ])
