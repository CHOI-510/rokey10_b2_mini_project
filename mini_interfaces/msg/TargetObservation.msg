# Acquisition timestamp, not inference completion. frame_id: map (global), base_link (local).
std_msgs/Header header
string source
string class_name
string target_id
bool detected
float32 confidence
bool position_valid
geometry_msgs/Point position
bool distance_valid
float32 distance_m
float32 bearing_rad
# Optional depth acquisition stamp: required for local metric observations.
builtin_interfaces/Time depth_stamp
