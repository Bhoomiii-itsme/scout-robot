# One object seen by perception (YOLO + VLM). Published inside SemanticScene on /semantic_descriptions.
# Required: object_id, class_label. All other fields optional.
string object_id
string class_label
float32 confidence
float32 distance_m            # metres along the camera ray (from depth)
string description            # VLM text for this object
string scene_summary
geometry_msgs/Point position  # optional, MAP frame
bool has_position             # set true only if `position` is valid
float32 bearing_rad           # angle from the camera axis, LEFT positive (see README)
