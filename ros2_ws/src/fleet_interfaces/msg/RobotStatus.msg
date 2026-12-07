string name

# What the robot is doing:
#   offline  its Nav2 isn't up yet
#   working  driving to a task's destination (see task)
#   homing   driving home because the queue is empty
#   home     parked at home
#   idle     free, but not at home (e.g. the drive home failed)
string state

# The task being worked on; id is empty unless state is "working".
TaskInfo task
