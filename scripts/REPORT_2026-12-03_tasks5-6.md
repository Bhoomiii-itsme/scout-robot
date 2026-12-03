# Scout robot: overnight report, Tasks 5 and 6 (3 Dec 2026)

**Status:** Tasks 1–6 are done. Task 7 has not started; it waits for you.
**Motors:** the wheels never moved. Both software locks were on for every run:
- `base_controller motors_enabled=false`
- `cmd_vel_gate motion_enabled=false`

`/cmd_vel` received **0 messages** in every test. `base_controller` never even had to ignore a command (count 0).
**Running now:** nothing. The stack is stopped and `ros2 node list` is empty. The VLM containers were not touched.

Paths: HOST = `~/Desktop/Scout_robot/capstone_slam`, which is CONTAINER `/workspace` in `scout_auto`.

---

## Task 5: Nav2 (odom frame, no map), checked with no goals sent

| Check (`check_nav2.sh post`) | Result |
|---|---|
| controller_server, planner_server, behavior_server, bt_navigator, velocity_smoother | all `active [3]` |
| `/navigate_to_pose` action | present (also through_poses, follow_path, compute_path_*, spin, wait) |
| `/local_costmap/costmap`, `/global_costmap/costmap` | publishing (global ≈ 0.7 Hz under load, 1 Hz configured) |
| footprint | published |
| `/cmd_vel` publishers | **only cmd_vel_gate** |
| cmd_vel_gate state | **LOCKED** |
| `/scan` (depthimage_to_laserscan) | 10.7 Hz |
| Result | **All checks passed** (`logs/stack/check_nav2_post.txt`) |

**Build:** the Nav2 humble 1.1.20 subset, plus BehaviorTree.CPP 3.8.7, bond_core, navigation_msgs and depthimage_to_laserscan 2.5.1.
- It went into `deps_ws`, built with 2 jobs, one package at a time, in Release.
- 26 packages, about 80 minutes in total.
- Logs: `logs/nav2_build_run1.log` and `logs/nav2_build.log`.
- `nav2_map_server` was left out because it needs GraphicsMagick and the Jetson has no internet. Odom mode loads no map, so nothing needs it.

**Image:** saved as `ros-slam:nav2-20261203`. `latest`, `backup-20261203` and `r35.4.1` are unchanged. deps_ws lives on the host mount, so the build is on disk regardless.

### Fixes during Task 5 (each original kept as `*.pre_*`)
1. **Build flag** (`debug/build_nav2.sh`): `--packages-skip nav2_map_server` became `--packages-ignore`. With "skip", `nav2_costmap_2d` still looked for map_server's install, although it is only a *test* dependency.
2. **bt_navigator failed to start, so the whole bringup aborted.**
   - Cause: the stock `navigate_through_poses` tree needs a `backup` server, and BackUp is left out on purpose (the L515 can't see behind the robot).
   - Fix: new `nav2_scout/behavior_trees/navigate_through_poses_no_backup.xml`, the stock tree without BackUp and with 4 retries like ours. `nav2_scout.launch.py` now passes it as `default_nav_through_poses_bt_xml`.
3. **safety_monitor crashed on its first status change.** rclpy does not allow one logging call site to switch between warn and info. I split it into two calls.
4. **check_nav2.sh** reported false FAILs:
   - `set -u` was set before the setup files were sourced, and those files use unset variables.
   - The 5–8 s CLI timeouts were too short: a `ros2` CLI call takes 6–8 s on the Xavier while Stage 1 and Nav2 run.
   - Now: `set -u` comes after sourcing, and every call uses `CHECK_TIMEOUT` (default 20 s).

---

## Task 6: agent layer, no-motion integration

The full chain was tested live: Stage 1 + Nav2 + safety + agent nodes. Only fake `/semantic_descriptions` and `/user_query` messages were published.

**Run A** (real safety monitor, which said STOP: no floor visible), `logs/stack/integration_A2_safety_stop.txt`: **PASS**
- goal_mux rejected all agent and operator goals, and Nav2 received **no** goal.
- `/cmd_vel_nav2` = 0 and `/cmd_vel` = 0.

**Run B** (`floor_check:=false`, both locks still on, fresh agent layer), `logs/stack/integration_B4_run1.txt`: **PASS**
- Human mode: a person did **not** trigger INVESTIGATE. The STATUS reply works.
- Autonomous mode: a new person led to INVESTIGATE with the goal in the **odom** frame.
- The goal went `/agent/navigate_to_pose` → goal_mux → Nav2 ("Begin navigating").
- The controller produced turn commands (w = 0.1–0.2 rad/s), and **the gate dropped all of them**: `/cmd_vel` = 0.
- Smoke led to a CRITICAL alert with `cancel=True`. The cancel reached Nav2 (status CANCELED), and action_node got CANCELED back.
- Ladder (new keyword) led to a WARNING without cancel.
- "any hazards?", "what do you see?" and "go to the door" all worked; the operator goal went through the mux at priority 3. "stop" cancelled it.

### Bugs found and fixed during Task 6
5. **Serious: action_node and query_node bypassed the goal mux.**
   - What happened: they sent goals straight to Nav2 even during a safety STOP. In the first run, 295 non-zero velocity commands reached the gate, and the gate was the only thing that held.
   - Cause: in Humble, rcl_action ignores a remap of an action *name*.
   - Fix (launch file only, no node code changed): `agent_system.launch.py` now remaps the five underlying `_action/*` topics and services.
   - Checked: `ros2 action info /navigate_to_pose` shows `goal_mux` as the only outside client (bt_navigator also lists itself as a client of its own server).
6. **alert_node** raised a new SAFETY_STOP alert whenever the status *text* changed. It now alerts only on entering STOP and on clearing.
7. **safety_monitor** status text included changing percentages. It now holds steady:
   - "floor drop ahead (no depth return where the floor should be)"
   - "floor drop ahead (floor farther than expected)"

   The numbers are still in the log.

**Tests after the fixes:** agent_nodes 142/142, scout_safety floor 5/5. Earlier: gate 9/9 and goal_mux 8/8.

### Decision engine: additions only, behaviour otherwise identical
The equivalence test against the 29 Nov engine passes. Reason in one line: **more words and labels the engine reacts to, for hazards a small indoor scout must not drive into or should report.**
```diff
 CRITICAL keywords (alert + cancel navigation)
+ gas leak, gas smell, smell of gas, carbon monoxide, smoldering, smouldering, ember, arcing   # fire/gas before flames
+ acid, corrosive, biohazard, radioactive                                                    # chemical/biological
+ trapped, not breathing, seizure, choking, drowning                                         # people in trouble
+ weapon, firearm                                                                            # security
 WARNING keywords (alert only)
+ uneven floor, uneven ground, pothole, step down, curb, kerb                                # terrain a low robot can't handle
+ icy, ice on the floor, oil on the floor, grease                                            # slippery
+ glass shard, nail(s) on the floor, barbed wire, ladder, gas cylinder, propane, hot surface # sharp/falling/pressurised
 HAZARD_CLASSES  + gun, firearm, weapon        # detector labels
 WARNING_CLASSES + ladder, gas cylinder, pothole
```
Other additions outside the engine: `goal_mux.py` (new), the safety-stop subscription in `alert_node`, and the `agent_system.launch.py` rewrite (map_frame odom, mux routing).

### Contract for the VLM node (`custom_msgs`)
Publish `custom_msgs/SemanticScene` on **`/semantic_descriptions`**:
- `header`
- `objects[]`
- `scene_summary`

Each `SemanticObject` has:
- **Required:** `object_id` (stable per tracked object) and `class_label`.
- **Optional:** `confidence`, `distance_m` (from depth, along the ray), `description` (VLM text) and `scene_summary`.
- **`bearing_rad`:** the angle from the camera axis, **left positive**.
- **`position` + `has_position`:** only if you have a real 3-D point. It must be in the agent's `map_frame`, which is **`odom`** in the current no-map setup. The .msg comment says "MAP frame"; read that as "the agent's map_frame".

Hazard words in `description` trigger alerts, so let the VLM describe hazards plainly (e.g. "smoke coming from a socket").

---

## Things to know before any motion (not fixed: Task 7 or your decision)
- **The floor check is untested on a real floor.** In every run the camera faced a wall about 0.5 m away from the desk, with the Jetson board in view. Only about 1% of depth pixels were valid, so the safety monitor *correctly* held STOP.
  - Before motion: put the robot on the floor in its driving pose and confirm `/safety/status` says `OK`.
  - Then confirm it goes to STOP at a table edge or step.
  - The L515 may return little depth on a floor seen at a grazing angle. If so, `invalid_is_drop` will false-STOP, and the thresholds need tuning on real data.
- **The CPU is near its limit with Stage 1 + Nav2.** Load was about 11, with about 9% idle.
  - Heaviest: realsense node ~96%, rgbd_odometry ~79%, safety_monitor ~33% (Python image decoding).
  - Effects: the global costmap runs at 0.7 Hz instead of 1 Hz, bt_navigator logs "tick rate exceeded", and the safety monitor sees occasional "camera blind" gaps over 1 s.
  - The VLM is not running yet, so this needs a look before everything runs together.
- **USB errors:** UVC `control_transfer ... Resource temporarily unavailable` warnings continue (parked for Task 7).
- **Instant retries:** when the mux rejects a goal, action_node retries immediately: 3 attempts in about 0.3 s, then gives up. This is original engine behaviour, so I left it unchanged.
- **Engine memory:** the engine remembers visited or failed spots (0.75 m) and hazards (1.5 m, 120 s). Repeated tests with a robot that never moves can therefore skip INVESTIGATE, which is correct. The integration test now notes: run it on a freshly started agent layer.
- **Task 7 items, unchanged:** VO yaw / gyro not reaching the EKF, VO rate, the UVC watchdog, and the 10+ min soak test.
- **`rtabmap.db`:** `Scout_robot/rtabmap_data/rtabmap.db` is test data. The original 145 MB database is still in `~/rtabmap_data`.
- **Clock:** the Jetson clock resets to 2000 after a reboot. Set it before running: `docker exec scout_auto date -u -s '<UTC now>'`.

## Hardware interlock: please add before you say "yes, you can move the motors"
- A physical E-stop or switch in the **motor power line**, separate from the Jetson.
- Wheels on blocks for the first motion test.

The software locks are two separate read-only parameters, but they cannot cover a stuck ESP32 or a firmware bug.

---

## How to run it yourself (HOST: `ssh nvidia@192.168.55.1`, then `docker exec -it scout_auto bash`)
CONTAINER, everything locked, for looking around:
```bash
bash /workspace/debug/stack.sh up agent
```
```bash
bash /workspace/robot_ws/src/nav2_scout/scripts/check_nav2.sh post
```
```bash
python3 /workspace/debug/test_agent_integration.py
```
```bash
bash /workspace/debug/stack.sh down
```
Or the one-shot version, which logs to `logs/nomotion_<mode>_<time>/`:
```bash
bash /workspace/debug/run_nomotion_test.sh agent
```

## Files changed tonight (all on the Jetson, originals kept as `*.pre_*`)
- `debug/build_nav2.sh` (`.run1` kept)
- `nav2_scout`:
  - `launch/nav2_scout.launch.py`
  - `scripts/check_nav2.sh`
  - `behavior_trees/navigate_through_poses_no_backup.xml` (new)
- `scout_safety/scout_safety/safety_monitor.py`
- `agent_nodes`:
  - `launch/agent_system.launch.py`
  - `agent_nodes/alert_node.py`
- New debug tools (read-only):
  - `debug/stack.sh`
  - `debug/run_nomotion_test.sh`
  - `debug/test_agent_integration.py`
  - `debug/probe_floor.py`
  - `debug/probe_view.py`
  - `debug/probe_tf_age.py`
  - `debug/probe_investigate.py`
