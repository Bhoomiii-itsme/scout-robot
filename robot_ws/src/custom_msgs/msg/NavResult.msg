# Published by action_node on /nav_result (exactly one per goal)
bool success
string status                 # SUCCEEDED | FAILED | CANCELED
geometry_msgs/PoseStamped final_pose    # robot pose in the map frame when the goal ended (empty frame_id = unknown)
