# One camera frame for the scene-box prompt (SPEC_PERCEPTION 10.9).
std_msgs/Header header              # the image header: stamp and optical frame
uint32 request_id
string camera
uint32 box_width                    # reply boxes are given in these pixels
uint32 box_height                   # (the camera_info size, as detector boxes)
sensor_msgs/CompressedImage image   # the frame, already within 1024 x 768
uint8 priority                      # 0 clock-driven; 1 targeted at a survivor or QR cell (plan P9b), sent first
