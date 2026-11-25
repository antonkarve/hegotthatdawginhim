std_msgs/Header header        # frame_id "arena"; stamp = time of the camera frame the detection came from
uint32 hint_id                # stable per physical feature; repeated hints for the same feature reuse it
uint8 KIND_UNKNOWN=0
uint8 KIND_CURTAIN=1
uint8 KIND_STAIRS=2
uint8 KIND_UNEVEN_TERRAIN=3
uint8 KIND_SLOTS=4            # slots obstacle; cells and position as terrain
uint8 KIND_FINAL_BOUNDARY=5   # red tape across the final cell's opening
uint8 kind
int32 near_cell_x             # stairs, terrain, slots: the cell itself
int32 near_cell_y             # curtain: the cell on the robot's side; final boundary: the final cell
int32 far_cell_x              # stairs, terrain, slots: same as near
int32 far_cell_y              # curtain: the adjacent cell beyond it; final boundary: the cell outside the opening
geometry_msgs/Point position  # stairs: nearest observed point where the stairs meet the floor (approximate); terrain, slots: cell centre; curtain: shared boundary midpoint; final boundary: measured tape midpoint (not snapped to the grid)
float32 confidence            # 0..1
