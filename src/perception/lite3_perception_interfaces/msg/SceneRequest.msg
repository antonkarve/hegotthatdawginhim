std_msgs/Header header              # stamp = image stamp
uint32 request_id
int32 cell_x
int32 cell_y
string[] cameras                    # views included, in mosaic order
sensor_msgs/CompressedImage image   # mosaic, already within 1024 x 768
