# Free space around the car from the lidar (robocar-safety). Distances in m, capped at
# the node's max_range.
std_msgs/Header header
float32 front             # free straight ahead of the front bumper, in the car's width + margin
float32 rear              # free straight behind the rear bumper
float32 left              # gap between the left side and the nearest point beside the car
float32 right
float32 arc               # free along the currently commanded steering arc
float32 nearest           # nearest return to the car's outline
float32 nearest_angle     # its direction, rad (0 = ahead, + = left)
