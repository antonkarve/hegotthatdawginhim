std_msgs/Header header              # frame_id "map"; stamp = image stamp
string camera                       # front | left | right
string class_name                   # our class (classes.yaml), not the model's
float32 score
vision_msgs/BoundingBox2D bbox      # pixels, in the source image
bool has_position
geometry_msgs/Point position        # map
geometry_msgs/Vector3 facing        # unit, horizontal: from target towards the camera, map frame
float32 range_m                     # horizontal distance camera -> target
float32 top_height_m                # height of box top above floor; NaN if not computed
bool valid                          # false if rejected (e.g. survivor top too high)
string reject_reason
