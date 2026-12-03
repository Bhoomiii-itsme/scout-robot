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

LoRa instead of ESP-NOW: `bash debug/run_radio_link.sh start "-p port:=/dev/ttyUSB0 -p baud:=9600 -p mode:=transparent -p min_gap_s:=1.0 -p max_line:=200"`
(`mode:=rylr` for REYAX modules) and pick the same radio type and baud on the operator site.

Test without radios: `robot_ws/src/scout_web/tools/fake_radio_pair.py` + `test_radio_operator.py`.

## Licences of bundled files
`docs/vosk/vosk.js` (vosk-browser 0.0.8) and `docs/vosk/model.tar.gz` (vosk-model-small-en-us-0.15) are Apache-2.0;
see `docs/vosk/README.txt`.
