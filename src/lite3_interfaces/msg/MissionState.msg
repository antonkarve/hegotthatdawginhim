std_msgs/Header header
uint8 STATE_UNKNOWN=0
uint8 STATE_EXPLORING=1
uint8 STATE_APPROACHING=2
uint8 STATE_ON_STAIRS=3
uint8 STATE_ON_TERRAIN=4
uint8 STATE_PUSHING_CURTAIN=5
uint8 STATE_FINISHING=6       # heading to or in the final cell
uint8 STATE_PAUSED=7          # stopped: waiting to start, marshal stop (rule 12), or safety stop
uint8 STATE_MANUAL=8          # under manual teleoperation (rule 3)
uint8 STATE_LAUNCH_ALIGN=9    # stopped in the final cell; launch_seq controls yaw (SPEC 7.3)
uint8 state
