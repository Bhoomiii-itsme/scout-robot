# Scout robot

Capstone indoor robot on a Jetson Xavier NX (L4T R35.6.4, Ubuntu 20.04, ROS 2 Humble from source, CycloneDDS).
RealSense L515 + ESP32 base, RTAB-Map SLAM, Nav2, a safety layer, an agent layer, and an on-board VLM.

## How you talk to the robot

```
 operator laptop (Chrome/Edge)                ESP-NOW                robot (Jetson)
 ┌──────────────────────────────┐   ESP32 ))) ~~~~~~ ((( ESP32   ┌────────────────────────────────────────┐
 │ Operator site (GitHub Pages) │── USB ─┘                 └─ USB ──│ radio_link node                        │
 │ push-to-talk (offline Vosk)  │   text only: commands, status,    │  /user_query → query_node → goal_mux → │
 │ captions · replies · alerts  │   captions, replies, alerts       │  Nav2 → cmd_vel_gate → base (locked)   │
 │ status · STOP                │                                   │  /vlm/caption, /user_response, /alerts │
 └──────────────────────────────┘                                   └────────────────────────────────────────┘
 Wi-Fi / USB (testing only):  http://<jetson>:8080  →  web_console node: RTAB-Map map + depth image
```

- **Radio**: two ESP32 boards running `robot_ws/src/scout_web/firmware/scout_espnow_bridge` (same sketch on both,
  auto-pairing, encrypted). One on the laptop's USB, one on a Jetson USB port. See `firmware/README.md`.
  LoRa modules also work with the same software (`mode:=transparent` / `mode:=rylr`).
- **Operator site**: `docs/` (served by GitHub Pages). Open it in Chrome or Edge, plug in the laptop ESP32,
  press **Connect radio**. After the first visit it works offline (service worker), including the 41 MB
  offline speech model. Speech-to-text runs in the browser, never on the Jetson.
- **Radio link** (robot): `robot_ws/src/scout_web/scout_web/radio_link.py`. One short ASCII line per packet
  with a checksum; the protocol is documented at the top of that file.
- **Map/depth test view** (robot, temporary): `robot_ws/src/scout_web/scout_web/web_console.py`.
  View-only; it is a separate node, so removing it later = not starting it (or deleting the node and `static/`).

- **Boot question**: when the stack is up, the robot asks over the radio *"Scout is ready. Start exploring the
  area now?"*. The site shows **Start** / **Not yet** (and reads it aloud; answer by voice with yes/no).
  "Start" (or later "Continue") sets `/explore/approved` and RELEASES motion (`/motion/release`, from radio_link).
  STOP (button or saying "stop"), "Not yet" or a lost radio link (no heartbeat for 8 s) lock the motors at once.
  The release only matters when the robot is ARMED: `ARM_MOTORS=true` in `/etc/default/scout-robot` starts
  base_controller and cmd_vel_gate with `motors_enabled/enable_motion:=true require_release:=true`. Default is
  `ARM_MOTORS=false`: always locked. Test: `debug/test_release.py` (fake serial port, no wheels).
- **Master lock** (on top of the arming): type `master lock on` / `master lock off` in the website's command box. ON keeps the motors locked whatever you answer; OFF lets yes/continue release them and STOP lock them. Spoken "master lock" is ignored. Saved on the robot in `debug/state/master_lock` (survives reboots; missing file = ON). Turning it off never moves the robot by itself: say or press "continue" afterwards.
- **Map + depth on the site**: shown only when the robot reports a running map server (status token `N`) and
  this browser can actually load it (same Wi-Fi, or the USB link). On a radio-only link the card stays hidden.
  From the GitHub Pages site, Chrome asks once to allow local-network access; for `https://<jetson>:8443`
  open that address once and accept the robot's certificate.

### Motion safety
Remote links only ever publish operator **text** on `/user_query`; they never publish `/cmd_vel` or goals.
Text that would move the robot (go to …, autonomous mode) is refused on the robot unless
`allow_motion_commands:=true` **and** `cmd_vel_gate` is FORWARDING **and** the base reports motors enabled.
`stop` is always accepted. Both motor locks stay on until the team decides otherwise.

## Repository layout

| Path | What |
|---|---|
| `robot_ws/src/` | our ROS 2 packages: `robot_base`, `scout_safety`, `nav2_scout`, `agent_nodes`, `custom_msgs`, `scout_web` |
| `deps.repos` | third-party ROS sources built in `deps_ws` (never `apt install ros-humble-*` on this Jetson) |
| `debug/` | test, soak and launch helper scripts (run inside / around the `scout_auto` container) |
| `scripts/` | Stage-1 launch/check scripts and reports |
| `vlm/python_files/` | VLM nodes and comparison scripts (weights not in git, see `vlm/README.md`) |
| `docs/` | operator site for GitHub Pages (built by `robot_ws/src/scout_web/tools/build_site.sh docs`) |

## Running on the robot

```bash
# build (inside scout_auto): source BOTH underlays first
source /opt/ros/humble/install/setup.bash && source /workspace/deps_ws/install/setup.bash
cd /workspace/robot_ws && colcon build --symlink-install
# static web files are copied at build time: rebuild scout_web after editing static/

# on the Jetson host
bash debug/run_web_console.sh start          # map + depth test view on :8080
bash debug/run_radio_link.sh start             # ESP-NOW bridge on the first USB serial ESP32
```

### Start at boot (systemd)
`scripts/systemd/` holds the units: `scout-vlm` (loads the VLM first and waits for "models ready") →
`scout-stack` (locked stack) → `scout-radio` (ESP-NOW link + boot question); `scout-web` (map/depth server)
runs beside them. All are pulled in by `scout-robot.target`. The steps are in `debug/boot/scout_boot.sh`;
settings (e.g. `STAGE1_ARGS="delete_db:=false"` keeps the saved map) go in `/etc/default/scout-robot`.
```bash
sudo bash scripts/systemd/install.sh        # on the Jetson, from capstone_slam/ (the repo's scripts/ folder)
sudo systemctl start scout-robot.target     # or reboot
journalctl -u scout-vlm -u scout-stack -u scout-radio -u scout-web -f
```

LoRa instead of ESP-NOW: `bash debug/run_radio_link.sh start "-p port:=/dev/ttyUSB0 -p baud:=9600 -p mode:=transparent -p min_gap_s:=1.0 -p max_line:=200"`
(`mode:=rylr` for REYAX modules) and pick the same radio type and baud on the operator site.

Test without radios: `robot_ws/src/scout_web/tools/fake_radio_pair.py` + `test_radio_operator.py`.

## Licences of bundled files
`docs/vosk/vosk.js` (vosk-browser 0.0.8) and `docs/vosk/model.tar.gz` (vosk-model-small-en-us-0.15) are Apache-2.0;
see `docs/vosk/README.txt`.
