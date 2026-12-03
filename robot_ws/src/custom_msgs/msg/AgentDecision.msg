# Published by decision_node on /agent_decisions
std_msgs/Header header
string decision_type          # INVESTIGATE | REPLAN | ALERT  (IDLE is never published)
float32 priority
string reason
string object_id
string class_label
string alert_level            # INFO | WARNING | CRITICAL
bool requires_navigation
bool cancel_navigation        # true: action_node must cancel the active NAV2 goal now
geometry_msgs/PoseStamped target_pose   # goal for INVESTIGATE/REPLAN; hazard location for ALERT (informational)
