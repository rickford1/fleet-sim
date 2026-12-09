"""Single un-namespaced robot (topics on /odom, /scan, ...), used for SLAM mapping.

Spawns at the home of the first robot in the site's robots.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fleet_bringup.site import (
    DEFAULT_SITE, available_sites, load_site)


def launch_setup(context):
    gazebo_pkg = get_package_share_directory('gazebo_ros')
    description_pkg = get_package_share_directory('fleet_robot_description')
    localization_pkg = get_package_share_directory('fleet_localization')

    site = load_site(LaunchConfiguration('site').perform(context))
    home = site.robots[0]
    use_sim_time = LaunchConfiguration('use_sim_time')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': site.world_file}.items(),
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_pkg, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'fleet_robot',
            '-x', str(home['x']),
            '-y', str(home['y']),
            '-z', '0.05',
            '-Y', str(home.get('yaw', 0.0)),
        ],
        output='screen',
    )

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(localization_pkg, 'launch', 'ekf.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return [gazebo, robot_state_publisher, spawn_robot, ekf]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'site', default_value=DEFAULT_SITE,
            description=f'Which site to load: {", ".join(available_sites())}'),
        OpaqueFunction(function=launch_setup),
    ])
