std_msgs/Header header        # frame_id "map"; stamp = time of the supporting observation
uint8 KIND_UNKNOWN=0
uint8 KIND_ROOM=1
uint8 KIND_SURVIVOR=2
uint8 KIND_QR=3
uint8 KIND_HAZARD=4
uint8 KIND_OBJECT=5
uint8 kind
uint32 id                     # unique per finding; reused for updates
uint32 linked_id              # e.g. QR report -> survivor id; 0 = none
string label                  # room type, hazard symbol, QR text, object name
geometry_msgs/Point position  # in map
float32 confidence            # 0..1
string evidence               # short human-readable justification
