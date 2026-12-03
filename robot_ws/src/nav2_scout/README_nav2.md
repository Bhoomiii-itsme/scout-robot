# nav2_scout — Nav2 for the scout robot

Nav2 **Humble 1.1.9**, Regulated Pure Pursuit + NavFn A\*, costmaps fed by the L515 depth image (via `depthimage_to_laserscan`).
The map problem is left aside: the default **no-map mode** runs everything in the `odom` frame, so Nav2 and the agent nodes work without RTAB-Map's `/map`.

## What was verified here, and what was not
Verified (automatically, `tools/validate_config.py`, 465 checks): every parameter name in both YAML files exists in the Nav2 1.1.9 source (a misspelled ROS parameter is silently ignored, so this matters); every plugin class, every behaviour-tree node and every `plugin_lib_names` entry exists; executables and lifecycle node names match; frames are consistent; speed limits respect the firmware (wheel speed ≤ 0.27 m/s, rotation ≥ 0.09 m/s so the wheels don't stall). I also checked the validator itself by injecting mistakes: it caught all of them.

**Not verified: nothing here has been built or run.** My sandbox has no ROS 2 or Jetson. `install_nav2_deps.sh` (source build on Ubuntu 20.04 / ARM) and the launch file are untested; the dependency list and git tags were checked against GitHub. Treat the first build as the real test.

## Files
```
config/nav2_params_odom.yaml   default: no map needed
config/nav2_params_map.yaml    generated from the odom file; for when /map + map->odom work
behavior_trees/navigate_no_backup.xml   stock tree minus BackUp (camera is blind behind), 4 retries
launch/nav2_scout.launch.py    mode:=odom|map, starts Nav2 + depthimage_to_laserscan
scripts/install_nav2_deps.sh   source build inside the container (idempotent)
scripts/check_nav2.sh pre|post read-only health checks, never moves the robot
tools/validate_config.py       config-vs-source checker;  tools/make_map_params.py regenerates the map file
```

## Do this, in order
1. **HOST:** stop the VLM container (`docker stop <vlm>`). The Nav2 compile needs ~1.5 GB per job and the Xavier has 6.8 GB shared. Make sure swap is on.
2. **HOST:** copy `nav2_scout/` into `~/capstone_slam/robot_ws/src/`.
3. **CONTAINER (`docker exec -it scout_auto bash`):**
   `bash /workspace/robot_ws/src/nav2_scout/scripts/install_nav2_deps.sh` (long; it builds only what is missing, one package at a time), then
   `cd /workspace/robot_ws && colcon build --packages-select nav2_scout && source install/setup.bash`.
   If the script stops, send me the last 40 lines; it prints which dependency failed.
4. **HOST:** `docker commit scout_slam capstone/ros-slam:r35.4.1-nav2` so this survives a container re-create. Restart the VLM container afterwards.
5. Start your Stage-1 stack (camera, EKF, `base_controller`, robot_state_publisher), then in a second container shell: `bash check_nav2.sh pre`.
6. `ros2 launch nav2_scout nav2_scout.launch.py`, then `bash check_nav2.sh post` (all five nodes must be `active`).

## Three gates — fix these before blaming Nav2
* **Odometry yaw (biggest risk).** Your Stage-1 log says y and yaw were *exactly 0* after the 1 m drive. Nav2 cannot steer without a working yaw. Hand-turn the robot ~90° and check `ros2 topic echo /odometry/filtered --field pose.pose.orientation`. If it does not change, fix the EKF input first (a fallback is to feed Nav2 the wheel odometry plus gyro).
* **Depth QoS.** `depthimage_to_laserscan` subscribes *reliable*; if the camera publishes *best effort* the scan stays empty. `check_nav2.sh pre` tells you which it is.
* **Camera must be level.** The scan is a thin horizontal band of the depth image at lens height (20.95 cm; the depth cloud covers floor to 23 cm). If the camera tilts down even ~5°, the floor ~1.2 m ahead appears as a wall and the robot refuses to move. Point it at an empty floor, run `ros2 topic echo --once /scan`: ranges should be `nan`/`inf` or far, not ~1 m across the whole width. Raise or lower `scan_height:=` (rows) if needed.

## First motion tests (wheels on blocks first, then floor with 1 m clear ahead, someone at the power switch)
1. `ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: odom}, pose: {position: {x: 0.6, y: 0.0}, orientation: {w: 1.0}}}}"` → drives ~0.6 m and stops.
2. A goal 90° to one side → it should turn in place first (rotate-to-heading), then drive.
3. Put a box in front → it should stop or route around, not touch it; after ~a minute it should spin 90° and eventually report FAILED (decision engine then replans).
4. Emergency stop = Ctrl-C the launch or the power switch; `base_controller` also zeroes the motors 0.5 s after the last `/cmd_vel`.

## Hooking up the agent nodes
`ros2 launch agent_nodes agent_system.launch.py map_frame:=odom` (use `map_frame:=map` only with `mode:=map`). The frame must match Nav2's. In odom mode make sure the VLM does not publish object `position` values expressed in `map` (leave `has_position` false and the engine estimates positions from the robot pose, distance and bearing in `odom`). Stay in HUMAN mode until steps 1–3 above work.

## Limits you should know about
* **The robot is partly blind:** nothing closer than ~0.3 m, nothing outside the ~70° view, nothing behind, nothing lower than ~11 cm (cables, thresholds). Obstacles are remembered for 5 s (local) / 15 s (global) after the camera looks away, and that is all. A bumper/IR ring or cliff sensor is the real fix; Nav2's `collision_monitor` is a cheap software layer to add next.
* **No-map mode:** odometry drifts, and the global costmap is a rolling 12 × 12 m window, so a goal more than ~5 m away is refused. Unseen space is treated as free, so the planner may route through unexplored areas and replan once the camera sees an obstacle.
* **CPU:** the Xavier already runs SLAM + VLM. Rates are low on purpose (controller 10 Hz, local costmap 5 Hz, global 1 Hz). Watch `top`; if a node starves, lower `update_frequency` first.
* **Speeds** are conservative (0.15 m/s) because the firmware stalls below ~0.09 m/s per wheel. Raise `desired_linear_vel` only together with `max_velocity` in the smoother (the validator tells you if the outer wheel would exceed 0.27 m/s).

## Tuning cheat-sheet
Drives into obstacles → raise `inflation_radius` / `observation_persistence`. Won't pass doorways → lower `inflation_radius` (min 0.2) or `cost_scaling_factor`. Wobbles → raise `lookahead_dist`. Stops short or never "arrives" → raise `xy_goal_tolerance`. Spins forever at the start → check the odometry-yaw gate. After any edit to the odom YAML run `python3 tools/make_map_params.py` to refresh the map-mode file, and `tools/validate_config.py` (see the file header) before copying to the robot.
