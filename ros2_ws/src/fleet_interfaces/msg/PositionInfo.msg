# A named place in the position registry, in the map frame.
string label
float64 x
float64 y
# Heading the robot ends up facing, in radians (0 = facing +x).
float64 yaw
# True for "home_<robot>" entries, which come from robots.yaml and can't be edited.
bool is_home
