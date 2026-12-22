uint8 IDLE=0
uint8 PREPARING=1
uint8 NAVIGATING=2
uint8 ARRIVED=3
uint8 FAILED=4

std_msgs/Header header
uint8 state
bool localization_ready
float32 distance_remaining
string reason
