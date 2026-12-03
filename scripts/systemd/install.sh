#!/usr/bin/env bash
# Install the Scout boot units on the Jetson. Run with sudo:  sudo bash install.sh
# Order at boot: scout-vlm (waits for "models ready") -> scout-stack (locked) -> scout-radio. scout-web runs beside.
# The motors stay LOCKED: the units only start software; nothing here enables motion.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
install -m 644 "$HERE"/scout-vlm.service "$HERE"/scout-stack.service "$HERE"/scout-radio.service \
  "$HERE"/scout-web.service "$HERE"/scout-robot.target /etc/systemd/system/
[ -f /etc/default/scout-robot ] || install -m 644 "$HERE"/scout-robot.default /etc/default/scout-robot
systemctl daemon-reload
systemctl enable scout-vlm.service scout-stack.service scout-radio.service scout-web.service scout-robot.target
echo "installed. Start now without rebooting:  sudo systemctl start scout-robot.target"
echo "follow it:  journalctl -u scout-vlm -u scout-stack -u scout-radio -u scout-web -f"
