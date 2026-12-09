"""Position registry: label -> map pose, loaded from fleet_bringup's config.

Any map works as long as its positions are defined in positions.yaml. Each
robot's spawn pose in robots.yaml is added as "home_<name>".
"""
import os
from dataclasses import dataclass

import yaml


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


def load_robots(robots_file):
    """Returns {robot name: home Pose2D}, in roster order."""
    with open(robots_file, 'r') as f:
        robots = yaml.safe_load(f)['robots']
    return {r['name']: Pose2D(float(r['x']), float(r['y']), float(r.get('yaw', 0.0)))
            for r in robots}


def load_positions(positions_file, homes):
    """Returns {label: Pose2D} for every named position plus every robot's home."""
    with open(positions_file, 'r') as f:
        entries = yaml.safe_load(f).get('positions') or {}
    positions = {label: Pose2D(float(p['x']), float(p['y']), float(p.get('yaw', 0.0)))
                 for label, p in entries.items()}
    for name, pose in homes.items():
        positions[home_label(name)] = pose
    return positions


def home_label(robot_name):
    return f'home_{robot_name}'


def is_home_label(label):
    return label.startswith('home_')


SAVED_HEADER = """\
# Position registry: named places on the map that tasks can send a robot to.
# Coordinates are in the map frame, in metres; yaw (radians) is the heading the
# robot ends up facing and defaults to 0 (facing +x).
#
# Homes are not listed here: each robot's spawn pose in robots.yaml is
# registered automatically as "home_<name>".
#
# The dispatcher rewrites this file when positions are added, moved or removed
# (e.g. from the dispatcher GUI), so comments other than this header are lost.
"""


def save_positions(positions_file, positions):
    """Writes every non-home position back to positions_file.

    Returns the real path written (the installed file is a symlink to the
    source tree under colcon --symlink-install, so edits land in src/).
    """
    entries = {label: {'x': round(p.x, 3), 'y': round(p.y, 3), 'yaw': round(p.yaw, 4)}
               for label, p in sorted(positions.items()) if not is_home_label(label)}
    path = os.path.realpath(positions_file)
    with open(path, 'w') as f:
        f.write(SAVED_HEADER)
        yaml.safe_dump({'positions': entries}, f, default_flow_style=None, sort_keys=False)
    return path
