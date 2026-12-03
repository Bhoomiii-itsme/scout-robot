# Published by alert_node on /alerts
std_msgs/Header header
string level                  # INFO | WARNING | CRITICAL
string event                  # NEW_OBJECT | OBJECT_DISAPPEARED | NAVIGATION_FAILURE | HAZARD | SAFETY_STOP | SAFETY_CLEARED
string object_id
string class_label
string message
float32 priority
string mode                   # AUTONOMOUS_AGENT | HUMAN_MONITORING
