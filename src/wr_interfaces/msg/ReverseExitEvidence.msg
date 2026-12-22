# Independent, time-aligned observations. All distances in m, angles in rad.
# Distance remaining is positive on rail and zero at the verified road stop.
std_msgs/Header header
bool rear_observed
bool rear_clear
bool reference_valid
float32 distance_remaining
float32 lateral_error
float32 heading_error
bool surface_feedback_valid
uint8 rail_contact_mask
bool road_confirmed
