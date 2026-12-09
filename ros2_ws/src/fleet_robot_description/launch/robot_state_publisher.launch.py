import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('fleet_robot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'fleet_robot.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    camera = LaunchConfiguration('camera')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for this robot (e.g. robot1) when spawning more than one',
        ),
        DeclareLaunchArgument(
            'camera',
            default_value='false',
            description='Add the front camera (true for robots with camera: true in robots.yaml)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                # value_type=str: the URDF is text. Without it, launch tries to read
                # it as YAML first, and a colon in an XML comment breaks that.
                'robot_description': ParameterValue(Command(
                    ['xacro ', xacro_file, ' robot_name:=', namespace, ' camera:=', camera]),
                    value_type=str),
            }],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ],
        ),
    ])
