std_msgs/Header header
uint32 request_id
string backend                      # course (cloud until 2026-11-26)
int32 cell_x
int32 cell_y
bool success
string error                        # empty on success
string scene_type                   # one of scene_types, or "none"
string[] object_labels              # subset of object_labels
string[] hazard_labels              # subset of hazard_labels
bool printed_person_visible
bool qr_visible
float32 confidence                  # 0..1
string evidence
float32 latency_s
string raw_json
