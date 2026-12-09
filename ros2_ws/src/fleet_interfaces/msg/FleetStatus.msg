# Published by the dispatcher on /fleet/status whenever anything changes, and once
# a second regardless.
builtin_interfaces/Time stamp
RobotStatus[] robots
# Waiting tasks, in the order they will run.
TaskInfo[] queue
# Every destination a task can be sent to, sorted by label.
PositionInfo[] positions
