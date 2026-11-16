std_msgs/Header header        # frame_id "arena"
uint8 KIND_UNKNOWN=0
uint8 KIND_CURTAIN=1
uint8 KIND_STAIRS=2
uint8 KIND_UNEVEN_TERRAIN=3
uint8 kind
int32 near_cell_x             # stairs, terrain: the cell itself
int32 near_cell_y             # curtain: the cell on the robot's side
int32 far_cell_x              # stairs, terrain: same as near
int32 far_cell_y              # curtain: the adjacent cell beyond it
geometry_msgs/Point position  # cell centre, or the shared boundary midpoint for a curtain
float32 confidence            # 0..1
