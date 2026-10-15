# Standardized drone telemetry — autopilot-agnostic.
# This is what the rest of the system consumes; it never sees px4_msgs.

# Frame: local NED (North-East-Down), metres.  Up is NEGATIVE z.
# Matches PX4's convention so the PX4 backend maps 1:1.

std_msgs/Header header

# Vehicle identity (which drone this is — critical for Milestone 3 swarm)
uint16 drone_id

# --- State ---
bool armed
bool offboard

# --- Position ---
float32[3] position_ned     # [x North, y East, z Down]
float32[3] target_ned       # commanded target [x, y, z]

# --- Battery (0-100), -1 if unknown ---
float32 battery_pct
