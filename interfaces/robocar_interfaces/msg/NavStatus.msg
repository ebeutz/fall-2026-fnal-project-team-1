# GPS route following (robocar-navigator).
uint8 MODE_IDLE=0         # no route running
uint8 MODE_FOLLOWING=1    # driving the route
uint8 MODE_WAITING=2      # route running, held: a person in the path, or nobody looking for people (see message)
uint8 MODE_AVOIDING=3     # leaving the route to go around an obstacle (traffic cone)
uint8 MODE_ARRIVED=4      # reached the end of the route
uint8 MODE_NO_FIX=5       # route running, waiting for a GPS fix
uint8 MODE_PAUSED=6       # route paused: by 'pause', or by the emergency stop ('resume' to go on)

std_msgs/Header header
uint8 mode
string route              # name of the loaded route ("" if none)
bool recording            # a route is being recorded from GPS fixes
uint32 recorded_points
uint32 waypoint_index     # next waypoint
uint32 waypoint_count
float64 route_length      # m
float64 distance_remaining  # m along the route
float64 cross_track       # m from the route (+ = left of it)
float64 latitude          # current position (NaN without a fix)
float64 longitude
float64 heading           # deg clockwise from north (NaN while unknown)
float64 speed             # m/s commanded
float64 steering          # rad commanded
bool fix                  # a usable GPS fix is available
string message            # human-readable detail
