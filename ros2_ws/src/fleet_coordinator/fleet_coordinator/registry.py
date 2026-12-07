"""Position registry: label -> map pose, loaded from fleet_bringup's config.

Any map works as long as its positions are defined in positions.yaml. Each
robot's spawn pose in robots.yaml is added as "home_<name>".
"""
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
