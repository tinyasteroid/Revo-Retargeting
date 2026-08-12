# All points are in the side-specific palm-local right-handed frame, in meters.
# These points are source-independent hand geometry. They must never be fed
# directly to the legacy MANUS frame transform.
std_msgs/Header header
string side
string source
bool valid
bool stale
float32 tracking_confidence

# [index, middle, ring, little] x [MCP, PIP, DIP], in degrees.
float64[12] finger_flexion_deg
# [index, middle, ring, little], relative to middle, in degrees.
float64[4] finger_spread_deg

geometry_msgs/Point thumb_tip
bool thumb_tip_valid
geometry_msgs/Point[4] finger_tips
bool[4] finger_tip_valid
geometry_msgs/Point thumb_distal
bool thumb_distal_valid
geometry_msgs/Point thumb_proximal
bool thumb_proximal_valid

# The same required thumb landmarks after a producer-specific adapter has
# converted them into the common Revo3 thumb-IK target frame, in meters.
# The retarget core consumes these fields, not producer-frame coordinates.
geometry_msgs/Point thumb_ik_tip
bool thumb_ik_tip_valid
geometry_msgs/Point[4] thumb_ik_finger_tips
bool[4] thumb_ik_finger_tip_valid
geometry_msgs/Point thumb_ik_distal
bool thumb_ik_distal_valid
geometry_msgs/Point thumb_ik_proximal
bool thumb_ik_proximal_valid

# [ThumbMCPSpread, ThumbMCPStretch, ThumbPIPStretch, ThumbDIPStretch], in degrees.
float64[4] thumb_posture_deg
bool[4] thumb_posture_valid
