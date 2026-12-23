# Low-bandwidth telemetry (BEST_EFFORT); never used for motion decisions.
std_msgs/Header header
string source
string event
string status
string detail
# Acquisition timestamp if available; 0 means unavailable.
builtin_interfaces/Time capture_stamp
# NaN means unmeasured. Duration is local monotonic elapsed, never ROS time subtraction.
float64 duration_ms
float64 capture_age_ms
float64 rgb_depth_skew_ms
uint64 payload_bytes
uint32 width
uint32 height
string encoding
# Robot pose or actual Nav2 goal in map frame when valid.
bool pose_valid
float64 x
float64 y
float64 yaw
