from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('extended_nodes', default_value='false',
                              description='several boxes, safety pause and waypoints'),
        Node(package='bt_executor', executable='bt_executor', output='screen',
             parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=bool)
                          for k in ('use_sim_time', 'extended_nodes')}]),
    ])
