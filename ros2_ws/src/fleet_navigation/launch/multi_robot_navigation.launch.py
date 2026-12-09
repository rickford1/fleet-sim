import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fleet_bringup.site import DEFAULT_SITE, available_sites, load_site, nav2_params_for


def launch_setup(context):
    bringup_dir = get_package_share_directory('nav2_bringup')
    nav_pkg = get_package_share_directory('fleet_navigation')

    site = load_site(LaunchConfiguration('site').perform(context))
    map_file = site.require_map()
    base_params = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')

    # One full Nav2 stack (map_server, AMCL, planner, controller, bt_navigator...)
    # per robot, each pushed into its own namespace, all pointed at the site's
    # shared map - matching the robots.yaml roster that multi_robot_sim.launch.py spawns.
    actions = []
    for robot in site.robots:
        name = robot['name']
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_dir, 'launch', 'bringup_launch.py')
                ),
                launch_arguments={
                    'namespace': name,
                    'use_namespace': 'True',
                    'map': map_file,
                    'params_file': nav2_params_for(base_params, robot, namespace=name),
                    'use_sim_time': 'true',
                }.items(),
            )
        )

    # Camera robots: apriltag_ros finds tags in the camera image and publishes each
    # as a TF frame; tag_localizer turns a tag seen while stopped into an AMCL reset.
    tags = site.tags
    for robot in site.camera_robots():
        if not tags:
            break
        name = robot['name']
        actions.append(Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag',
            namespace=name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'image_transport': 'raw',
                'family': '36h11',
                'size': float(tags[0]['size']),
                'max_hamming': 0,
                'detector.threads': 1,
                'detector.decimate': 1.0,
            }],
            remappings=[
                ('image_rect', 'camera/image_raw'),
                ('camera_info', 'camera/camera_info'),
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ],
        ))
        actions.append(Node(
            package='fleet_localization',
            executable='tag_localizer.py',
            name='tag_localizer',
            namespace=name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'tag_ids': [int(t['id']) for t in tags],
                'tag_x': [float(t['x']) for t in tags],
                'tag_y': [float(t['y']) for t in tags],
                'tag_yaw': [float(t['yaw']) for t in tags],
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ))

    # Publishes every other robot's footprint into each robot's costmap, so robots
    # avoid each other based on known positions rather than needing to see each other.
    actions.append(
        Node(
            package='fleet_coordinator',
            executable='fleet_state',
            name='fleet_state',
            output='screen',
            parameters=[{'use_sim_time': True, 'robots_file': site.robots_file}],
        )
    )

    # Takes tasks on /fleet/submit_task, assigns each to the robot with the shortest
    # path to it, and sends robots home when the queue is empty.
    actions.append(
        Node(
            package='fleet_coordinator',
            executable='dispatcher',
            name='dispatcher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robots_file': site.robots_file,
                'positions_file': site.positions_file,
            }],
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'site', default_value=DEFAULT_SITE,
            description=f'Which site to load: {", ".join(available_sites())}'),
        OpaqueFunction(function=launch_setup),
    ])
