# VLM (runs in the `vlm-transformer` container on the Jetson)

Final node: `python_files/smolvlm_kd_ros_node.py` (distilled SmolVLM-256M + YOLOv8s), publishes `/vlm/caption`.
It captions on a new object class, on a `/vlm/trigger` request, or every 30 s. Start it before the robot stack.

Model weights are not in git (hundreds of MB to GB). On the robot they are in `vlm/models/`:
- `smolvlm-256m-kd` (distilled student; loads with the teacher's processor from `models/smolvlm`)
- `smolvlm` (HuggingFaceTB/SmolVLM-256M-Instruct processor + teacher)
- `yolov8s.pt` (Ultralytics)
