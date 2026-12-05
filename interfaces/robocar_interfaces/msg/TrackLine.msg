# The track's yellow centre line as the camera sees it (robocar-detector): points on the
# ground in the car frame (base_link: x forward of the rear axle, y to the left, metres).
# Published for every colour frame the detector processes, also when no line is found.
uint8 COLOUR_PRIOR=0      # the line's colour is not learnt yet: a broad prior for yellow
uint8 COLOUR_LEARNING=1   # learning it from what the camera sees now
uint8 COLOUR_LEARNT=2     # learnt, and following the light as it changes

std_msgs/Header header
bool found                # a line was found in this frame
float32 confidence        # 0..1: how much line there is, and how well its colour fits
float32[] x               # points along the line, nearest to the car first, about 0.1 m apart
float32[] y
float32 offset            # where the line passes the rear axle (+ = left of the car), m
float32 heading           # direction of the line near the car (rad, + = towards the left)
float32 curvature         # over the first metres (1/m, + = bending to the left)
float32 range             # how much of the line was seen, m along it
uint32 segments           # paint marks the line was put together from (dashes)
bool camera_ready         # the camera knows its height and tilt (the floor): without them
                          # nothing in the image can be placed on the ground
uint8 colour_state
float32 colour_progress   # 0..1 while learning
uint8[3] colour_rgb       # the line colour as the camera sees it now (for the website)
float32 frame_ms          # time the line finding took for this frame
string calibration        # the colour calibration in words
