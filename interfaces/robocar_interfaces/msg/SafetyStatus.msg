# What the safety governor (robocar-safety) is doing.
uint8 STATE_IDLE=0            # no motion commanded
uint8 STATE_CLEAR=1           # command passed through unchanged
uint8 STATE_SLOW=2            # speed reduced for an obstacle ahead
uint8 STATE_STOP_OBSTACLE=3   # held: obstacle within the stopping distance
uint8 STATE_STOP_PERSON=4     # held: person in the path
uint8 STATE_ESTOP=5           # held: emergency stop (phone or safety/estop topic)
uint8 STATE_NO_SCAN=6         # no recent lidar scan: speed limited to blind_speed

std_msgs/Header header
uint8 state
string source             # who is driving: "teleop", "nav" or "" (nobody)
float32 requested_speed   # m/s
float32 speed             # m/s actually sent on cmd_vel
float32 speed_limit       # m/s allowed right now in the commanded direction
float32 person_distance   # m to the nearest person in the path; NaN if none
bool estop
string reason
