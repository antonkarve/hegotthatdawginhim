std_msgs/Header header        # frame_id "arena"
uint32 request_id
uint8 TYPE_UNKNOWN=0
uint8 TYPE_APPROACH=1         # e.g. QR code seen but too small to decode
uint8 TYPE_SECOND_VIEW=2      # cell still unresolved; view it again
uint8 type
bool cancel                   # true: withdraw request_id
bool has_target
int32 cell_x                  # target cell, valid if has_target
int32 cell_y
bool has_point
geometry_msgs/Point point     # in arena, valid if has_point; e.g. the QR code's location on the wall
uint8 priority                # higher = more important
builtin_interfaces/Time expires
string reason                 # human-readable, for logs
