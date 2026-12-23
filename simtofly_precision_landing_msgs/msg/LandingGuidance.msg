# One atomic target-guidance sample. header.stamp is the original accepted
# measurement timestamp (never the publication timestamp).
# If valid is false, consumers MUST NOT use target_position or target_velocity.
# For a moving frame such as base_link, target_velocity is relative-coordinate
# rate in that frame, not world-frame target velocity.
uint8 STATUS_UNINITIALIZED=0
uint8 STATUS_TRACKING=1
uint8 STATUS_OUTLIER_REJECTED=2
uint8 STATUS_PREDICTED=3
uint8 STATUS_LOST=4

std_msgs/Header header
bool valid
uint8 tracking_status
float64 measurement_age_sec
geometry_msgs/Point target_position
geometry_msgs/Vector3 target_velocity
string rejection_reason
