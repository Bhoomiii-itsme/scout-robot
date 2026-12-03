# Scout robot

Capstone indoor robot on a Jetson Xavier NX (L4T R35.6.4, Ubuntu 20.04, ROS 2 Humble from source, CycloneDDS).
RealSense L515 + ESP32 base, RTAB-Map SLAM, Nav2, a safety layer, an agent layer, and an on-board VLM.

## How you talk to the robot

```
 operator laptop (Chrome/Edge)                          robot (Jetson)
 ┌──────────────────────────────┐   LoRa radio   ┌──────────────────────────────────────────┐
 │ Operator site (GitHub Pages) │ ── USB ─ ))) ((( ─ USB ── lora_link node                    │
 │ push-to-talk (offline Vosk)  │  text only:    │   /user_query → query_node → goal_mux →   │
 │ captions · replies · alerts  │  commands,     │   Nav2 → cmd_vel_gate → base (both locked) │
 │ status · STOP                │  status, …     │   /vlm/caption, /user_response, /alerts   │
 └──────────────────────────────┘                └──────────────────────────────────────────┘
 Wi-Fi / USB (testing only):  http://<jetson>:8080  →  web_console node: RTAB-Map map + depth image
```

- **Operator site**: `docs/` (served by GitHub Pages). Open it in Chrome or Edge, plug the operator-side LoRa
  radio into the laptop, press **Connect radio**. After the first visit it works offline (service worker),
  including the 41 MB offline speech model. Speech-to-text runs in the browser, never on the Jetson.
- **LoRa link** (robot): `robot_ws/src/scout_web/scout_web/lora_link.py`. One short ASCII line per packet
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
bash debug/run_lora_link.sh start "-p port:=/dev/ttyUSB0 -p baud:=9600 -p mode:=transparent"
```

LoRa modules: `mode:=transparent` for EBYTE E22/E220/E32 (transparent mode) or an ESP32 LoRa board running a
serial↔LoRa passthrough; `mode:=rylr` for REYAX RYLR89x/RYLR998. Use the same mode and baud on the operator site.
Both radios must share frequency/channel/address settings (configured on the modules themselves).

Test without radios: `robot_ws/src/scout_web/tools/fake_radio_pair.py` + `test_lora_operator.py`.

## Licences of bundled files
`docs/vosk/vosk.js` (vosk-browser 0.0.8) and `docs/vosk/model.tar.gz` (vosk-model-small-en-us-0.15) are Apache-2.0;
see `docs/vosk/README.txt`.
