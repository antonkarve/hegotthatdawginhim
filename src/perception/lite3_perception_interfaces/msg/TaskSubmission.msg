std_msgs/Header header
string task_id
string task_type
string scene_type                   # "" if unused
string label                        # "" if unused
bool has_pos
float32 pos_x                       # arena, cell centre
float32 pos_y
string message                      # "" if unused
float32 score
bool provisional                    # scene from one query only (spec 11.3); diagnostics, not sent
