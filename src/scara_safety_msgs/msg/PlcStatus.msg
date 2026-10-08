# What the PLC reports back (read-only view of the existing control system)
std_msgs/Header header
bool connected
uint16 plc_heartbeat
uint8 safety_state_applied     # state the PLC is actually applying (echo)
uint16 speed_override_pct      # speed actually commanded to the robot by the PLC
bool robot_running
bool robot_paused
bool safeguard_open
bool estop_active
bool ros_link_ok_in_plc        # PLC's own watchdog verdict about the Linux link
bool fault_latched
uint16 plc_mode
float64[4] joints              # J1[rad] J2[rad] J3[m] J4[rad]
uint16 position_seq
float32 round_trip_ms
