import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def params_for(params_file, robot):
    """nav2_params.yaml for one robot from robots.yaml.

    Fills in <robot_namespace>, and tells AMCL the robot starts at its home pose
    (standing in for the home AprilTag), so no manual 2D Pose Estimate is needed.
    """
    name = robot['name']
    with open(params_file, 'r') as f:
        params = yaml.safe_load(f.read().replace('<robot_namespace>', f'/{name}'))
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {
        'x': float(robot['x']),
        'y': float(robot['y']),
        'z': 0.0,
        'yaw': float(robot.get('yaw', 0.0)),
    }
    out = tempfile.NamedTemporaryFile(
        'w', suffix='.yaml', prefix=f'nav2_params_{name}_', delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


def generate_launch_description():
    bringup_dir = get_package_share_directory('nav2_bringup')
    nav_pkg = get_package_share_directory('fleet_navigation')
    fleet_pkg = get_package_share_directory('fleet_bringup')

    map_file = os.path.join(nav_pkg, 'maps', 'fleet_world_map.yaml')
    base_params = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')

    robots_file = os.path.join(fleet_pkg, 'config', 'robots.yaml')
    with open(robots_file, 'r') as f:
        robots = yaml.safe_load(f)['robots']

    # One full Nav2 stack (map_server, AMCL, planner, controller, bt_navigator...)
    # per robot, each pushed into its own namespace, all pointed at the same shared
    # map - matching the robots.yaml roster that multi_robot_sim.launch.py spawns.
    actions = []
    for robot in robots:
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
                    'params_file': params_for(base_params, robot),
                    'use_sim_time': 'true',
                }.items(),
            )
        )

    # Publishes every other robot's footprint into each robot's costmap, so robots
    # avoid each other based on known positions rather than needing to see each other.
    actions.append(
        Node(
            package='fleet_coordinator',
            executable='fleet_state',
            name='fleet_state',
            output='screen',
            parameters=[{'use_sim_time': True, 'robots_file': robots_file}],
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
                'robots_file': robots_file,
                'positions_file': os.path.join(fleet_pkg, 'config', 'positions.yaml'),
            }],
        )
    )

    return LaunchDescription(actions)
