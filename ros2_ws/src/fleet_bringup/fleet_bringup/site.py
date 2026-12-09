"""Sites: everything that changes when the fleet moves to a different world.

Each site is a folder under fleet_bringup/config/sites/<name>/:

  site.yaml       which Gazebo world to load (package + path inside its share dir)
  robots.yaml     the robots, their spawn poses, which are also their homes
  positions.yaml  the position registry (named task destinations)
  map.yaml/.pgm   the saved SLAM map Nav2 localizes against (absent until mapped)
  tags.yaml       AprilTags mounted in the site (optional)

Every launch file takes a `site:=<name>` argument and resolves it through
load_site(), and the coordinator nodes get the resulting file paths.
"""
import math
import os
import tempfile
from dataclasses import dataclass

import yaml
from ament_index_python.packages import get_package_share_directory

DEFAULT_SITE = 'room'


@dataclass(frozen=True)
class Site:
    name: str
    directory: str
    world_file: str
    robots_file: str
    positions_file: str
    map_file: str
    robots: tuple  # dicts from robots.yaml: name, x, y, yaw, camera
    tags: tuple    # dicts from tags.yaml: id, x, y, z, yaw, size

    def camera_robots(self):
        return [r for r in self.robots if r.get('camera', False)]

    def require_map(self):
        """The map file, or a clear error if this site hasn't been mapped yet."""
        if not os.path.exists(self.map_file):
            raise RuntimeError(
                f'Site "{self.name}" has no map yet ({self.map_file}). Map it with '
                f'SLAM first; see "Mapping a site" in the README.')
        return self.map_file


def sites_dir():
    return os.path.join(get_package_share_directory('fleet_bringup'), 'config', 'sites')


def available_sites():
    return sorted(d for d in os.listdir(sites_dir())
                  if os.path.isfile(os.path.join(sites_dir(), d, 'site.yaml')))


def load_site(name=DEFAULT_SITE):
    directory = os.path.join(sites_dir(), name)
    if not os.path.isfile(os.path.join(directory, 'site.yaml')):
        raise ValueError(
            f'Unknown site "{name}". Available: {", ".join(available_sites())}')

    with open(os.path.join(directory, 'site.yaml'), 'r') as f:
        world = yaml.safe_load(f)['world']
    robots_file = os.path.join(directory, 'robots.yaml')
    with open(robots_file, 'r') as f:
        robots = tuple(yaml.safe_load(f)['robots'])
    tags = ()
    tags_file = os.path.join(directory, 'tags.yaml')
    if os.path.isfile(tags_file):
        with open(tags_file, 'r') as f:
            tags = tuple((yaml.safe_load(f) or {}).get('tags') or ())

    return Site(
        name=name,
        directory=directory,
        world_file=os.path.join(get_package_share_directory(world['package']), world['file']),
        robots_file=robots_file,
        positions_file=os.path.join(directory, 'positions.yaml'),
        map_file=os.path.join(directory, 'map.yaml'),
        robots=robots,
        tags=tags,
    )


def nav2_params_for(params_file, robot, namespace):
    """Writes a copy of nav2_params.yaml for one robot and returns its path.

    Fills in the <robot_namespace> placeholder ("/robot1", or "" for a single
    un-namespaced robot) and tells AMCL the robot starts at its home pose from
    robots.yaml (standing in for the home AprilTag), so no manual 2D Pose
    Estimate is needed.
    """
    with open(params_file, 'r') as f:
        text = f.read().replace('<robot_namespace>', f'/{namespace}' if namespace else '')
    params = yaml.safe_load(text)
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {
        'x': float(robot['x']),
        'y': float(robot['y']),
        'z': 0.0,
        'yaw': float(robot.get('yaw', 0.0)),
    }
    out = tempfile.NamedTemporaryFile(
        'w', suffix='.yaml', prefix=f'nav2_params_{namespace or "single"}_', delete=False)
    yaml.safe_dump(params, out)
    out.close()
    return out.name


TAG_SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="apriltag_{id}">
    <static>true</static>
    <link name="link">
      <!-- A thin square showing the tag on its +z face; the spawn pose turns +z to
           face the tag's yaw. Visual only, so it doesn't change the map. -->
      <visual name="tag">
        <geometry><box><size>{edge} {edge} 0.002</size></box></geometry>
        <material>
          <script>
            <uri>file://{materials}/scripts</uri>
            <uri>file://{materials}/textures</uri>
            <name>AprilTag/tag36h11_{id}</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def tag_spawn_args(tag, materials_dir):
    """spawn_entity.py arguments for one tag from tags.yaml.

    Writes the tag's SDF to a temp file. materials_dir holds scripts/apriltag.material
    and textures/tag36h11_<id>.png (fleet_sim_gazebo/models/apriltag/materials).
    """
    sdf = TAG_SDF.format(
        id=int(tag['id']), edge=float(tag['size']) * 10.0 / 8.0, materials=materials_dir)
    out = tempfile.NamedTemporaryFile(
        'w', suffix='.sdf', prefix=f'apriltag_{tag["id"]}_', delete=False)
    out.write(sdf)
    out.close()
    # Roll -90 deg turns the square's +z face to point along +y (yaw 90 deg); the
    # yaw then turns it to the tag's own heading.
    return [
        '-file', out.name,
        '-entity', f'apriltag_{tag["id"]}',
        '-x', str(tag['x']), '-y', str(tag['y']), '-z', str(tag['z']),
        '-R', str(-math.pi / 2), '-P', '0.0', '-Y', str(float(tag['yaw']) - math.pi / 2),
    ]
