std_msgs/Header header        # frame_id "map"
uint8 KIND_UNKNOWN=0
uint8 KIND_CURTAIN=1
uint8 KIND_STAIRS=2
uint8 KIND_UNEVEN_TERRAIN=3
uint8 kind
geometry_msgs/Point position
float32 confidence            # 0..1
