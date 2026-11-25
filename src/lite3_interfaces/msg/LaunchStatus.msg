# Drone launch alignment status, published by launch_seq on /launch_seq/status (SPEC 7.2, 7.3).
std_msgs/Header header        # stamp: camera frame time of the latest detection, or now if none
uint8 STATUS_IDLE=0           # mission state is not LAUNCH_ALIGN; launch_seq sends no commands
uint8 STATUS_SEARCHING=1      # in LAUNCH_ALIGN, target not detected
uint8 STATUS_ALIGNING=2       # in LAUNCH_ALIGN, target detected, rotating to centre it
uint8 STATUS_ALIGNED=3        # target centred within tolerance; robot held still; ready to launch
uint8 STATUS_FAILED=4         # timeout, yaw limit reached or fault; robot held still (see reason)
uint8 status
float32 error_px              # target centroid x minus image centre x, front colour image; positive: target right of centre; NaN if no target
float32 confidence            # detector confidence of the target, 0-1; 0 if no target
string reason                 # human-readable, for logs and the laptop
