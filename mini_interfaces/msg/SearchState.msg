# Additive interface; existing TargetObservation/TargetEstimate/ControlState unchanged.
std_msgs/Header header
bool map_ready
bool active
string phase
string waypoint_id
string zone
uint32 scan_index
uint32 scan_total
bool prediction_valid
geometry_msgs/Point prediction
string detail
