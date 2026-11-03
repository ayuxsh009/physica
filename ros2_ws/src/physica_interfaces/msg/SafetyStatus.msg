uint8 OK=0
uint8 LIMITED=1          # speed reduced (obstacle proximity)
uint8 BLOCKED=2          # forward motion blocked
uint8 ESTOP=3            # latched emergency stop
uint8 FAULT=4            # sensor/comm timeout

std_msgs/Header header
uint8 level
string[] active_violations
float32 min_obstacle_distance
bool estop_latched
