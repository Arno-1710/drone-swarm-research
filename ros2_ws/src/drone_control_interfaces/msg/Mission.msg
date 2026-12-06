# Per-UAV mission descriptor published on /uav_N/mission.
std_msgs/Header header

uint16 drone_id

# Mission type
uint8 TYPE_NONE=0
uint8 TYPE_TAKEOFF=1
uint8 TYPE_LAND=2
uint8 TYPE_GOTO=3
uint8 TYPE_HOLD=4
uint8 TYPE_RETURN_HOME=5
uint8 TYPE_CUSTOM=6
uint8 type

# altitude_m: metres up (positive). NaN/<=0 = use default (2.0) or unused.
float32 altitude_m

# TYPE_GOTO target; NaN = unused. Frame is given by header.frame_id:
#   "world_ned"  -> shared world NED (North, East, Down); subtracts per-UAV spawn offset
#   "local_ned"  -> PX4 local NED (origin = per-UAV spawn); "" treated as local_ned
# Up is NEGATIVE z (down is +z) in both NED frames. (TYPE_RETURN_HOME uses local home.)
float32[3] target_ned

float32 speed_mps

# Free-form label (e.g. "survey", "follow", "rtl")
string name
