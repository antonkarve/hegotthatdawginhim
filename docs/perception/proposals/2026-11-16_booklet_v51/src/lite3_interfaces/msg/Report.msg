std_msgs/Header header        # frame_id "arena"
string task_id                # e.g. M01
string task_type              # object | hazard | survivor | qr
string scene_type             # "" if unused or unknown
string label                  # "" if unused
bool has_cell
int32 cell_x
int32 cell_y
geometry_msgs/Point position  # cell centre in arena, valid if has_cell
string message                # QR text, "" if unused
float32 score                 # evidence score of the current hypothesis
uint8 STATUS_NONE=0           # nothing found yet
uint8 STATUS_PENDING=1        # queued or being sent
uint8 STATUS_ACCEPTED=2
uint8 STATUS_REJECTED=3       # server rejected the payload
uint8 STATUS_FAILING=4        # timeouts or network errors, still retrying
uint8 STATUS_INVALID=5        # failed our own vocabulary check, not sent
uint8 STATUS_DRY_RUN=6        # logged, not sent
uint8 status
string detail                 # rejection reason or error, "" otherwise
