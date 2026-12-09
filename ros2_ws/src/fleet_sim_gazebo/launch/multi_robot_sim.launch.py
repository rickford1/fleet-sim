import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fleet_bringup.site import (
    DEFAULT_SITE, available_sites, load_site, tag_spawn_args)


def launch_setup(context):
    gazebo_pkg = get_package_share_directory('gazebo_ros')
    sim_pkg = get_package_share_directory('fleet_sim_gazebo')
    description_pkg = get_package_share_directory('fleet_robot_description')
    localization_pkg = get_package_share_directory('fleet_localization')

    site = load_site(LaunchConfiguration('site').perform(context))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': site.world_file}.items(),
    )

    actions = [gazebo]

    # The site's AprilTags (tags.yaml), on the walls.
    materials = os.path.join(sim_pkg, 'models', 'apriltag', 'materials')
    for tag in site.tags:
        actions.append(Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=tag_spawn_args(tag, materials),
            output='screen',
        ))

    # One namespaced robot per entry in the site's robots.yaml, spawned at its home.
    for robot in site.robots:
        name = robot['name']

        robot_state_publisher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description_pkg, 'launch', 'robot_state_publisher.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'namespace': name,
                'camera': str(bool(robot.get('camera', False))).lower(),
            }.items(),
        )

        spawn_robot = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            namespace=name,
            arguments=[
                '-topic', 'robot_description',
                '-entity', name,
                '-x', str(robot['x']),
                '-y', str(robot['y']),
                '-z', '0.05',
                '-Y', str(robot.get('yaw', 0.0)),
            ],
            output='screen',
        )

        ekf = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(localization_pkg, 'launch', 'ekf.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'namespace': name,
            }.items(),
        )

        actions.append(robot_state_publisher)
        actions.append(spawn_robot)
        actions.append(ekf)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'site', default_value=DEFAULT_SITE,
            description=f'Which site to load: {", ".join(available_sites())}'),
        OpaqueFunction(function=launch_setup),
    ])
