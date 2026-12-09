# Simulated Robotics Fleet — Project Notes

Status: early, scope not locked yet. This file just tracks the idea as it develops.

## Concept
A small fleet of robots that pick up tasks from a priority queue: moving boxes,
going to designated areas. Need to work out how tasks get prioritized and
assigned across multiple robots.

## Planned path
1. Simulate in Gazebo and Isaac Sim first.
2. Once the logic works in sim, 3D print and build a small real fleet.

## Decisions so far

**Task / scheduling logic**
- Priority = weighted total of factors (deadline, distance, etc.), with an override
  flag that preempts the weighted score entirely.
- Central scheduler (avoids network timing / race condition / latency issues of
  decentralized bidding).
- A robot finishes its current task before taking a new one, unless an override
  interrupts it.
- Positions are arbitrary coordinates, not fixed waypoints. Resolved through a
  generic position registry/API (hashmap-style: label -> coords, e.g. pos a, b,
  c...) so any map can be uploaded and just needs its positions defined.
- Robot assignment: every free robot plans a path to the task's destination, and the
  shortest path wins (real Nav2 path length, not straight-line distance). This is
  the in-fleet version of Open-RMF's cost bidding.
- Sites: each world is a self-contained folder (world file reference, robots and
  homes, positions, map), selected with `site:=<name>`. Only the original 10 × 10 m
  room exists. Tried the AWS RoboMaker small warehouse and dropped it: too much world
  for how simple the project is right now.
- Built our own dispatcher instead of adopting Open-RMF, but with RMF-shaped pieces:
  a dispatcher, a per-robot adapter that is the only thing talking to Nav2, and a
  position registry. Integrating with RMF later (e.g. via `free_fleet`) would be a
  refactor, not a rewrite.

**Fleet / robot capabilities**
- Robot count: start small, but design for an expandable fleet (not hardcoded to N).
- Capability for now: nav-to-waypoint only, no manipulation yet.
- Robots are identical.
- Collision avoidance: central coordinator handles robot-vs-robot conflicts;
  onboard LiDAR or RGB-D handles local/dynamic obstacle avoidance.

**Software stack**
- ROS 2 (Humble, already installed) is the nav + comms layer, not just sim bridging.
- Sim order: Gazebo first, Isaac Sim after.
- Nav stack: Nav2.
- Scheduler is a ROS 2 node.

**Sim-to-real**
- Real platform: diff-drive, fully custom. See [hardware-brief.md](hardware-brief.md)
  for the specs the sim fixes, the parts still to choose, and the bring-up order.
- The real robot publishes the same topics as the sim (`cmd_vel` in; `wheel/odom`,
  `imu`, `scan`, camera out), so everything above the drivers runs unchanged.

## Roadmap

**Home position (AprilTag-anchored)**
- Each robot starts in a specific corner of the map: its "home" location.
- Home is ground truth, marked in the map with an AprilTag. A robot sets its home
  pose from the tag, so the position doesn't depend on odometry or AMCL drift.
- Robots return home after finishing a task or a set of tasks.
- Home is an entry in the position registry, like any other labeled position.
- In sim (2026-12-08): camera robots (`camera: true` in robots.yaml) run apriltag_ros
  plus a tag_localizer that resets AMCL from the home tag whenever the robot stops in
  front of it. One codebase with a per-robot flag, not a camera branch.
- Hardware rollout: prototype AprilTag detection on the Pi 4 first. Once it works,
  bring it to the Pi 5 (Humble in Docker) and the Jetson Nano.

**Later: map view in the dispatcher GUI**
- A small map in the GUI showing every robot's live position.
- Click a spot on the map to create a task there; the robots compete for it the
  same way they do now (shortest path wins).
- For now, positions are edited in the GUI's Positions tab, with coordinates
  picked by clicking in RViz.

**Later: AprilTags at pickup / drop-off**
- Tags at pickup and drop-off locations confirm the robot is at the right spot.
- Tags link to an internal API that the central coordinator keeps up to date, so a
  scanned tag can be checked against what the coordinator expects: right location,
  right object.

## Still open
- Camera for AprilTag detection: which sensor on a per-robot budget (Pi Camera Module
  v2 or a clone; a spare USB webcam is fine for the Pi 4 prototype), and where it
  mounts. The same camera can do object detection on the Jetson Nano (the Pi 4 is too
  slow for that); a mono camera can't feed Nav2's costmap, since it has no depth.
- What happens to a failed task: currently dropped and logged. Retry, or report it
  back to whoever submitted it?
- A task whose destination no robot can reach blocks the head of the queue (it's
  retried every second). Needs a timeout or a "skip and come back" rule.
- One home corner per robot (current sim setup) or a shared home area. Shared needs coordination when
  several robots return at once.
- Exact priority weighting formula (which factors, what weights).
- Fleet size target for first sim pass.
- Microcontroller/compute choice for the real robots.
- How much of the Nav2/scheduler code is expected to carry over to real hardware
  vs. needing a hardware abstraction layer.