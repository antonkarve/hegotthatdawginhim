std_msgs/Header header
uint32 request_id
uint8 TYPE_UNKNOWN=0
uint8 TYPE_APPROACH=1         # e.g. QR code too far to decode
uint8 TYPE_SECOND_VIEW=2      # VLM unsure; view the target from another position
uint8 type
bool cancel                   # true: withdraw request_id
bool has_target
geometry_msgs/Point target    # in map, valid if has_target
string room_type              # optional context
uint8 priority                # higher = more important
builtin_interfaces/Time expires
string reason                 # human-readable, for logs
