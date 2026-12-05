# Following the track's yellow centre line (robocar-navigator).
uint8 MODE_IDLE=0         # not driving
uint8 MODE_FOLLOWING=1    # following the line
uint8 MODE_WAITING=2      # held: a person in the path, nobody looking for people, or the
                          # camera not ready to place the line (see message)
uint8 MODE_AVOIDING=3     # off the line to go around an obstacle (traffic cone)
uint8 MODE_SEARCHING=4    # the line is out of sight for a moment: going on slowly where it was
uint8 MODE_LOST=5         # the line is gone: standing until it is seen again
uint8 MODE_PAUSED=6       # paused: by 'pause', or by the emergency stop ('resume' to go on)

uint8 STEERING_LEARNING=0 # the steering trim is being learnt (on straight stretches of line)
uint8 STEERING_LEARNT=1

std_msgs/Header header
uint8 mode
bool line_seen            # the camera sees the line now
float32 line_offset       # m from the car to the line at the rear axle (+ = line to the left)
float32 line_heading      # rad, the line's direction relative to the car's (+ = to the left)
float32 line_curvature    # 1/m
float32 line_range        # m of line in sight
float64 distance          # m driven along the line since 'start'
float64 speed             # m/s commanded
float64 steering          # rad commanded (the trim included)
float64 cruise_speed      # m/s on straight line
float32 lookahead         # m, how far along the line pure pursuit aims
float32 steering_trim     # rad, learnt, added to every steering command (+ = left)
uint8 steering_state
float32 steering_progress # 0..1 while learning
string steering_calibration  # the steering calibration in words
string message            # human-readable detail
