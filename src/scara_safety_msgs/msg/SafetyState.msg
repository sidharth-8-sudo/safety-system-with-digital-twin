# Safety-state REQUEST produced by the ROS 2 monitor. The PLC decides the actual robot reaction.
std_msgs/Header header
uint8 FAULT  = 0   # sensor/communication fault -> PLC must treat as at least as restrictive as RED (or its own fault reaction)
uint8 GREEN  = 1   # nobody in a monitored zone -> normal operation allowed
uint8 YELLOW = 2   # warning zone occupied -> reduced speed requested
uint8 RED    = 3   # danger zone occupied -> stop requested (existing PLC stop/pause behaviour)
uint8 state        # filtered output (hysteresis + release delay applied)
uint8 raw_state    # instantaneous evaluation, for diagnostics only
string zone_name   # name of the most restrictive occupied zone ("" if none)
float32 min_distance_m        # smallest distance robot-arm-to-person [m], -1 if nobody
uint16 num_persons
uint16 num_objects
float32 detection_age_s       # now - stamp of the detection data used
uint32 health_flags
uint32 HEALTH_CAMERA_STALE      = 1
uint32 HEALTH_PERCEPTION_STALE  = 2
uint32 HEALTH_PERCEPTION_INVALID= 4
uint32 HEALTH_JOINTS_STALE      = 8
uint32 HEALTH_TF_MISSING        = 16
uint32 HEALTH_PLC_LINK_DOWN     = 32
uint32 seq
