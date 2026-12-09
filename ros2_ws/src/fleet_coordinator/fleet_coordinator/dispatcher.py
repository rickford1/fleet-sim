"""Fleet dispatcher: takes tasks, picks a robot for each one, sends it there.

Tasks come in on the /fleet/submit_task service (fleet_interfaces/SubmitTask)
and wait in a queue. Once a second the dispatcher takes the task that should
run next and assigns it to a robot:

  * Which task first: override tasks, then higher priority, then oldest.
  * Which robot: every free robot plans a path to the destination, and the
    shortest path wins. Real path length, not straight-line distance, so a
    robot on the far side of a wall is correctly scored as further away.
  * A robot finishes its task before taking another, unless an override task
    arrives while no robot is free. Then the busy robot that can get there
    fastest is preempted, and its task goes back in the queue.
  * When the queue is empty, free robots drive back to their home.

A task that fails (Nav2 gives up) is dropped and logged, not retried.

/fleet/recall (std_srvs/Trigger) drops every task, queued and in progress, and
sends every robot home. /fleet/set_position and /fleet/remove_position edit the
position registry and save it back to positions.yaml. The dispatcher's state is published on /fleet/status
(fleet_interfaces/FleetStatus) for the GUI and anything else that wants it.
"""
import itertools
import math
import re
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

from fleet_bringup.site import DEFAULT_SITE, load_site
from fleet_interfaces.msg import FleetStatus, PositionInfo, RobotStatus, TaskInfo
from fleet_interfaces.srv import RemovePosition, SetPosition, SubmitTask
from fleet_coordinator.registry import (
    Pose2D, home_label, is_home_label, load_positions, load_robots, save_positions)
from fleet_coordinator.robot_adapter import RobotAdapter


@dataclass
class Task:
    id: str
    destination: str
    priority: int
    override: bool
    seq: int  # submission order

    def sort_key(self):
        """Smallest runs first: override, then higher priority, then oldest."""
        return (not self.override, -self.priority, self.seq)

    def __str__(self):
        flag = ', OVERRIDE' if self.override else ''
        return f'{self.id} (-> {self.destination}, priority {self.priority}{flag})'

    def to_msg(self):
        return TaskInfo(id=self.id, destination=self.destination,
                        priority=self.priority, override=self.override)


class Dispatcher(Node):

    def __init__(self):
        super().__init__('dispatcher')

        # The launch files pass the site's files; the defaults are the default site's.
        site = load_site(DEFAULT_SITE)
        robots_file = self.declare_parameter('robots_file', site.robots_file).value
        positions_file = self.declare_parameter('positions_file', site.positions_file).value
        # How long to wait for every robot's path estimate before deciding anyway.
        self.cost_timeout = self.declare_parameter('cost_timeout', 5.0).value

        homes = load_robots(robots_file)
        self.positions_file = positions_file
        self.positions = load_positions(positions_file, homes)
        self.robots = [RobotAdapter(self, name, home) for name, home in homes.items()]

        self.queue = []
        self.assignment = {r.name: None for r in self.robots}  # current Task, or None
        self.homing = set()  # robot names currently driving home
        # Robots that don't need sending home: already there, or the last attempt failed.
        # Everyone spawns at home.
        self.parked = {r.name for r in self.robots}
        self._task_ids = itertools.count(1)

        # The assignment round in progress, if any (costs are requested asynchronously).
        self._round = None
        self._round_ids = itertools.count(1)

        self.create_service(SubmitTask, '/fleet/submit_task', self._on_submit)
        self.create_service(Trigger, '/fleet/recall', self._on_recall)
        self.create_service(SetPosition, '/fleet/set_position', self._on_set_position)
        self.create_service(RemovePosition, '/fleet/remove_position', self._on_remove_position)
        # Transient local: a GUI that starts later still gets the latest status at once.
        self.status_pub = self.create_publisher(
            FleetStatus, '/fleet/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self._tick)

        names = ', '.join(r.name for r in self.robots)
        labels = ', '.join(sorted(self.positions))
        self.get_logger().info(f'Dispatching for {names}. Positions: {labels}')

    # ---- task intake -------------------------------------------------------

    def _on_submit(self, request, response):
        if request.destination not in self.positions:
            response.accepted = False
            response.message = (f'Unknown destination "{request.destination}". '
                                f'Known: {", ".join(sorted(self.positions))}')
            return response

        seq = next(self._task_ids)
        task = Task(f'task_{seq}', request.destination, request.priority,
                    request.override, seq)
        self.queue.append(task)
        self.get_logger().info(f'Queued {task}')
        self._publish_status()

        response.accepted = True
        response.task_id = task.id
        response.message = f'Queued; {len(self.queue)} task(s) waiting'
        return response

    def _on_recall(self, request, response):
        dropped = self._all_tasks()
        self.queue = []
        self._round = None  # any cost answers still in flight are ignored
        sent = 0
        for robot in self.robots:
            name = robot.name
            self.assignment[name] = None
            if name in self.parked and name not in self.homing:
                continue  # already home (or parked after a failed trip home)
            if not robot.is_ready():
                continue  # Nav2 not up, nothing to send a goal to
            self.homing.add(name)
            self.parked.discard(name)
            robot.navigate(robot.home, lambda ok, r=robot: self._on_home(r, ok))
            sent += 1

        response.success = True
        response.message = f'Sent {sent} robot(s) home, dropped {len(dropped)} task(s)'
        self.get_logger().warn(
            f'RECALL: {response.message}'
            + (f' ({", ".join(t.id for t in dropped)})' if dropped else ''))
        self._publish_status()
        return response

    # ---- position registry -------------------------------------------------

    def _on_set_position(self, request, response):
        label = request.label.strip()
        error = self._check_editable(label)
        if error is None and not re.fullmatch(r'[A-Za-z0-9_]+', label):
            error = 'Labels can only contain letters, digits and underscores'
        if error is None and not all(map(math.isfinite, (request.x, request.y, request.yaw))):
            error = 'x, y and yaw must be numbers'
        if error:
            response.success, response.message = False, error
            return response

        verb = 'Moved' if label in self.positions else 'Added'
        # Wrap yaw into (-pi, pi] so the file stays readable.
        yaw = math.atan2(math.sin(request.yaw), math.cos(request.yaw))
        self.positions[label] = Pose2D(request.x, request.y, yaw)
        return self._save_registry(response, f'{verb} {label} at ({request.x:.2f}, {request.y:.2f})')

    def _on_remove_position(self, request, response):
        label = request.label.strip()
        error = self._check_editable(label)
        if error is None and label not in self.positions:
            error = f'No position called "{label}"'
        if error is None:
            users = [t.id for t in self._all_tasks() if t.destination == label]
            if users:
                error = f'{label} is the destination of {", ".join(users)}'
        if error:
            response.success, response.message = False, error
            return response

        del self.positions[label]
        return self._save_registry(response, f'Removed {label}')

    def _check_editable(self, label):
        if not label:
            return 'Give the position a label'
        if is_home_label(label):
            return 'Homes come from robots.yaml and can\'t be edited here'
        return None

    def _all_tasks(self):
        return self.queue + [t for t in self.assignment.values() if t is not None]

    def _save_registry(self, response, message):
        try:
            path = save_positions(self.positions_file, self.positions)
        except OSError as e:
            response.success = False
            response.message = f'{message}, but saving failed: {e}. It lasts until restart.'
            self.get_logger().error(response.message)
        else:
            response.success, response.message = True, message
            self.get_logger().info(f'{message} (saved to {path})')
        self._publish_status()
        return response

    # ---- assignment --------------------------------------------------------

    def _tick(self):
        self._publish_status()
        if self._round is not None:
            if self._elapsed(self._round['started']) > self.cost_timeout:
                self._decide(self._round['id'])  # a planner never answered
            return

        if self.queue:
            self._start_round(min(self.queue, key=Task.sort_key))
        else:
            self._send_idle_robots_home()

    def _start_round(self, task):
        candidates = [r for r in self.robots
                      if self.assignment[r.name] is None and r.is_ready()]
        if not candidates and task.override:
            candidates = [r for r in self.robots
                          if self.assignment[r.name] is not None
                          and not self.assignment[r.name].override and r.is_ready()]
        if not candidates:
            return  # everyone busy; try again next tick

        round_id = next(self._round_ids)
        self._round = {'id': round_id, 'task': task, 'candidates': candidates,
                       'costs': {}, 'started': self.get_clock().now()}
        pose = self.positions[task.destination]
        for robot in candidates:
            robot.estimate_cost(
                pose, lambda cost, r=robot: self._on_cost(round_id, r, cost))

    def _on_cost(self, round_id, robot, cost):
        if self._round is None or self._round['id'] != round_id:
            return  # arrived after the round was decided
        self._round['costs'][robot.name] = cost
        if len(self._round['costs']) == len(self._round['candidates']):
            self._decide(round_id)

    def _decide(self, round_id):
        if self._round is None or self._round['id'] != round_id:
            return
        task, candidates, costs = (
            self._round['task'], self._round['candidates'], self._round['costs'])
        self._round = None

        reachable = {r.name: costs[r.name] for r in candidates
                     if costs.get(r.name) is not None}
        if not reachable:
            self.get_logger().warn(
                f'No robot can plan a path to {task.destination} for {task.id} yet; '
                'will retry', throttle_duration_sec=10.0)
            return

        best_name = min(reachable, key=reachable.get)
        best = next(r for r in candidates if r.name == best_name)
        scores = ', '.join(f'{n} {c:.1f} m' for n, c in sorted(reachable.items()))

        # Only set when this is an override round and best was busy (it may have
        # finished while its path was being planned, in which case nothing is preempted).
        preempted = self.assignment[best.name]
        if preempted is not None:
            self.queue.append(preempted)  # keeps its old seq, so it stays near the front
            self.get_logger().warn(f'{best.name} preempted: {preempted} back in the queue')

        self.queue.remove(task)
        self.get_logger().info(f'Assigned {task} to {best.name} [{scores}]')
        self._run(best, task)

    def _run(self, robot, task):
        self.assignment[robot.name] = task
        self.homing.discard(robot.name)
        self.parked.discard(robot.name)
        robot.navigate(self.positions[task.destination],
                       lambda ok: self._on_task_done(robot, task, ok))
        self._publish_status()

    def _on_task_done(self, robot, task, succeeded):
        if self.assignment[robot.name] is not task:
            return
        self.assignment[robot.name] = None
        if succeeded:
            self.get_logger().info(f'{robot.name} finished {task.id} at {task.destination}')
        else:
            self.get_logger().error(
                f'{robot.name} failed {task.id} (Nav2 could not reach {task.destination}); '
                'dropping it')
        if task.destination == home_label(robot.name):
            self.parked.add(robot.name)
        self._publish_status()

    # ---- going home --------------------------------------------------------

    def _send_idle_robots_home(self):
        for robot in self.robots:
            name = robot.name
            if (self.assignment[name] is not None or name in self.homing
                    or name in self.parked or not robot.is_ready()):
                continue
            self.homing.add(name)
            self.get_logger().info(f'Queue empty: sending {name} home')
            robot.navigate(robot.home, lambda ok, r=robot: self._on_home(r, ok))
            self._publish_status()

    def _on_home(self, robot, succeeded):
        self.homing.discard(robot.name)
        self.parked.add(robot.name)  # on failure too, so it isn't retried every tick
        if succeeded:
            self.get_logger().info(f'{robot.name} is home')
        else:
            self.get_logger().warn(f'{robot.name} could not get home; leaving it where it is')
        self._publish_status()

    # ---- status ------------------------------------------------------------

    def _robot_state(self, robot):
        name = robot.name
        if self.assignment[name] is not None:
            return 'working'
        if name in self.homing:
            return 'homing'
        if not robot.is_ready():
            return 'offline'
        return 'home' if name in self.parked else 'idle'

    def _publish_status(self):
        msg = FleetStatus(stamp=self.get_clock().now().to_msg())
        msg.positions = [
            PositionInfo(label=label, x=p.x, y=p.y, yaw=p.yaw, is_home=is_home_label(label))
            for label, p in sorted(self.positions.items())]
        for robot in self.robots:
            task = self.assignment[robot.name]
            msg.robots.append(RobotStatus(
                name=robot.name, state=self._robot_state(robot),
                task=task.to_msg() if task else TaskInfo()))
        msg.queue = [t.to_msg() for t in sorted(self.queue, key=Task.sort_key)]
        self.status_pub.publish(msg)

    def _elapsed(self, start):
        return (self.get_clock().now() - start).nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = Dispatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
