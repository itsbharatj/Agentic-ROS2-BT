"""Gazebo, robot, controllers and bridge only. cell.launch.py includes this."""
import os
import re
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


# stress world: name -> colour of the four extra cubes
MORE_CUBES = {'cube_orange': '0.95 0.40 0.02', 'cube_pink': '0.95 0.35 0.65', 'cube_purple': '0.35 0.10 0.55', 'cube_black': '0.05 0.05 0.05'}


def stress_world(text):
    """Four more cubes and a second box, copied from the models that are there. They start parked out of view."""
    def model(name):
        return re.search(rf'  <model name="{name}">.*?</model>\n', text, re.S)[0]
    cube, box, extra = model('cube_red'), model('box'), []
    for i, (name, rgb) in enumerate(MORE_CUBES.items()):
        m = cube.replace('cube_red', name).replace('0.85 0.08 0.08 1', rgb + ' 1')
        extra.append(re.sub(r'<pose>[^<]*</pose>', f'<pose>-0.19 {-0.45 + 0.08 * i:.2f} 0.02 0 0 0</pose>', m, count=1))
    extra.append(re.sub(r'<pose>[^<]*</pose>', '<pose>0.28 -0.27 0 0 0 0</pose>', box.replace('name="box"', 'name="box_right"'), count=1))
    return text.replace('  <model name="cube_red">', ''.join(extra) + '  <model name="cube_red">')


def world_file(scene_cam, stress=False):
    path = os.path.join(get_package_share_directory('yam_sim'), 'worlds', 'yam_cell.sdf')
    if scene_cam and not stress:
        return path
    text = open(path).read()
    if stress:
        text = stress_world(text)
    out = os.path.join(tempfile.mkdtemp(prefix='yam_cell_'), 'yam_cell.sdf')
    with open(out, 'w') as f:
        f.write(text if scene_cam else re.sub(r'<!--scene_cam-->.*?<!--/scene_cam-->', '', text, flags=re.S))
    return out


def setup(context):
    scene_cam = LaunchConfiguration('scene_cam').perform(context).lower() in ('true', '1', 'on')
    stress = LaunchConfiguration('stress').perform(context).lower() in ('true', '1', 'on')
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
    models = ['box', 'cube_red', 'cube_green', 'cube_blue', 'cube_yellow'] + (['box_right', *MORE_CUBES] if stress else [])
    for m in models:
        t = f'/model/{m}/pose' + ('_static' if m.startswith('box') else '')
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
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v', '1', world_file(scene_cam, stress)], output='screen',
                       additional_env={'LD_LIBRARY_PATH': gz_library_path()}, on_exit=Shutdown()),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': urdf}, sim_time]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='log', arguments=bridge,
             remappings=remaps, parameters=[sim_time]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
        Node(package='yam_sim', executable='scene_manager.py', output='screen', parameters=[{'stress': stress}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene_cam', default_value='true', description='render the angled video camera'),
        DeclareLaunchArgument('stress', default_value='false', description='8 cubes and 2 boxes'),
        OpaqueFunction(function=setup),
    ])
