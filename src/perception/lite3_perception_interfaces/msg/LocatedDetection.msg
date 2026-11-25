std_msgs/Header header              # frame_id "arena"; stamp = image stamp
string camera                       # front | left | right
string class_name                   # our class (classes.yaml), not the model's
float32 score
vision_msgs/BoundingBox2D bbox      # pixels, in the source image
bool has_position
geometry_msgs/Point position        # arena
geometry_msgs/Point camera_position # arena; used by the margin bias
float32 range_m                     # horizontal distance camera -> target
float32 top_height_m                # height of box top above floor; NaN if not computed
bool has_floor_position
geometry_msgs/Point floor_position   # arena, z = 0: floor-ray hit of the box's bottom centre (stairs, uneven_terrain)
float32 floor_yaw                   # arena yaw of a floor line (final_tape: the line's direction), radians; NaN otherwise
bool valid                          # false if rejected (e.g. survivor top too high)
string reject_reason
