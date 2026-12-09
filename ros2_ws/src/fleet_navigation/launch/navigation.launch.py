"""Nav2 for the single un-namespaced robot from fleet_sim.launch.py."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from fleet_bringup.site import DEFAULT_SITE, available_sites, load_site, nav2_params_for


def launch_setup(context):
    bringup_pkg = get_package_share_directory('nav2_bringup')
    nav_pkg = get_package_share_directory('fleet_navigation')

    site = load_site(LaunchConfiguration('site').perform(context))
    # fleet_sim.launch.py spawns the single robot at the first robot's home.
    params_file = nav2_params_for(
        os.path.join(nav_pkg, 'config', 'nav2_params.yaml'), site.robots[0], namespace='')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': site.require_map(),
            'params_file': params_file,
            'use_sim_time': 'true',
        }.items(),
    )

    return [bringup]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'site', default_value=DEFAULT_SITE,
            description=f'Which site to load: {", ".join(available_sites())}'),
        OpaqueFunction(function=launch_setup),
    ])
