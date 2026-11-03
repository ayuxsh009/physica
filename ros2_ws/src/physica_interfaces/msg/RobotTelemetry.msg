uint8 MODE_IDLE=0
uint8 MODE_MANUAL=1
uint8 MODE_AUTONOMOUS=2
uint8 MODE_EXTERNAL=3

std_msgs/Header header
string robot_id
uint64 sequence
geometry_msgs/Pose2D pose            # from wheel odometry
float64 linear_velocity
float64 angular_velocity
uint8 control_mode                   # MODE_* above
string autonomy_state                # FSM state name
SafetyStatus safety
