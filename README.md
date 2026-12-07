# fleet-sim

A small fleet of robots that pick tasks off a priority queue: moving boxes,
going to designated areas. Central ROS 2 scheduler assigns tasks to robots
based on a weighted priority score, with an override that preempts everything
else.

## Plan
1. Simulate in Gazebo first, then Isaac Sim.
2. Get a single robot driving around in sim.
3. Build out the fleet scheduler and multi-robot coordination.
4. 3D print and build a small real fleet.

See [fleet-notes.md](fleet-notes.md) for the full design notes and open questions.

## Stack
- ROS 2 Humble
- Gazebo (sim), Isaac Sim (later)
- Nav2

## Running the sim

Requires ROS 2 Humble and `ros-humble-gazebo-ros-pkgs` installed. Build the workspace first:

```
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

**Terminal 1 — launch the sim** (Gazebo + robot_state_publisher + spawns the robot):
```
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch fleet_sim_gazebo fleet_sim.launch.py
```
Leave this running — `Ctrl+C` shuts down Gazebo and all the nodes cleanly.

**Terminal 2 — drive it:**
```
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Click into this terminal (it needs keyboard focus) and use `i`/`,`/`j`/`l` etc. to drive.

**Terminal 3 (optional) — watch odometry:**
```
source /opt/ros/humble/setup.bash
ros2 topic echo /odom --field pose.pose.position
```

## Running multiple robots

`fleet_bringup/config/robots.yaml` is the single source of truth for the fleet roster —
add, remove, or reposition a robot there and both the sim spawn and Nav2 bringup below
pick it up automatically, no other files to touch. Each robot gets its own namespace
(`/robot1/...`, `/robot2/...`) — separate `cmd_vel`, `odom`, `scan`, and `tf` per robot.

**Terminal 1 — spawn the fleet:**
```
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch fleet_sim_gazebo multi_robot_sim.launch.py
```

**Terminal 2 — Nav2 for every robot in the roster** (one full independent Nav2 stack per
robot — map_server, AMCL, planner, controller, bt_navigator — all against the same shared
map):
```
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch fleet_navigation multi_robot_navigation.launch.py
```

Drive an individual robot by namespacing teleop's topic:
```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel
```

Set a Nav2 goal for one robot specifically in RViz: use the Displays panel to set the
"2D Pose Estimate"/"2D Nav Goal" tools' topic to that robot's namespace (e.g.
`/robot1/initialpose`, `/robot1/goal_pose`), or just open two RViz instances via
`ros2 launch nav2_bringup rviz_launch.py namespace:=robot1 use_namespace:=True` (and
again with `robot2`, etc.).

## Dispatching tasks

`multi_robot_navigation.launch.py` also starts the fleet coordinator
(`fleet_coordinator` package):

- **`dispatcher`** takes tasks, picks a robot for each and sends it there. Each free
  robot plans a path to the destination, and the shortest *path* (not straight-line
  distance) wins. When the queue is empty, robots drive back home.
- **`fleet_state`** shares every robot's position with the others' Nav2 costmaps, so
  they avoid each other.

Each robot starts at its home corner (its pose in `robots.yaml`), and AMCL is told
it's there, so robots are localized at startup with no 2D Pose Estimate needed.
Destinations are named in `fleet_bringup/config/positions.yaml` (`pos_a` to `pos_d`),
plus `home_robot1` and `home_robot2`.

Submit a task:
```
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 service call /fleet/submit_task fleet_interfaces/srv/SubmitTask "{destination: pos_a, priority: 1}"
```

- Higher `priority` runs first; ties go to the oldest task.
- `override: true` jumps the queue. If no robot is free, it preempts the robot that can
  get there fastest, and that robot's task goes back in the queue.
- Watch the Terminal 2 output for `[dispatcher]` lines: what was queued, who got it and
  each robot's path cost, and arrivals.

Recall the fleet (drops every task, queued and in progress, and sends every robot home):
```
ros2 service call /fleet/recall std_srvs/srv/Trigger
```

The dispatcher's live state (each robot's state and task, plus the queue) is on
`/fleet/status`:
```
ros2 topic echo /fleet/status
```

### Dispatcher GUI

A small window that does all of the above: shows each robot's state and task and the
queue, submits tasks, and has a "Recall all robots" button.
```
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run fleet_gui dispatcher_gui
```
It talks only to the dispatcher, so it can be opened and closed at any time while the
sim is running.

## Sensor fusion (IMU + wheel odom)

Each robot has a simulated IMU in addition to the lidar. A `robot_localization` EKF
(`fleet_localization` package) fuses the raw wheel odometry (`wheel/odom`, from the
`diff_drive` Gazebo plugin) with the IMU to produce the robot's actual `/odom` topic and
the `odom -> base_link` TF — AMCL and the rest of Nav2 consume that fused estimate, not
raw wheel odom directly. This starts automatically as part of both `fleet_sim.launch.py`
and `multi_robot_sim.launch.py`, nothing extra to run.

To inspect it directly:
```
ros2 topic echo /wheel/odom --field twist.twist   # raw wheel odometry (EKF input)
ros2 topic echo /imu --field angular_velocity      # raw IMU (EKF input)
ros2 topic echo /odom --field pose.pose            # EKF-fused output (what Nav2 sees)
```
