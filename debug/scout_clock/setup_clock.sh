#!/bin/bash
# Run once on the Jetson as root:  sudo bash ~/scout_clock/setup_clock.sh [EPOCH]  (EPOCH = laptop "date -u +%s")
set -euo pipefail
cd "$(dirname "$0")"
install -o root -g root -m 0755 scout-clock /usr/local/sbin/scout-clock
cat > /etc/systemd/system/scout-clock.service <<'U'
[Unit]
Description=Scout clock: restore time from rtc0/stamp at boot, save at shutdown
DefaultDependencies=no
After=local-fs.target
Before=sysinit.target time-sync.target shutdown.target
Conflicts=shutdown.target
[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/sbin/scout-clock restore
ExecStop=/usr/local/sbin/scout-clock save
[Install]
WantedBy=sysinit.target
U
cat > /etc/systemd/system/scout-clock-save.service <<'U'
[Unit]
Description=Scout clock: save time to stamp and rtc0
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/scout-clock save
U
cat > /etc/systemd/system/scout-clock-save.timer <<'U'
[Unit]
Description=Scout clock: save time every 15 minutes
[Timer]
OnBootSec=5min
OnUnitActiveSec=15min
[Install]
WantedBy=timers.target
U
# lets nvidia (and Claude over ssh) resync from the laptop without a password; only this root-owned script
echo 'nvidia ALL=(root) NOPASSWD: /usr/local/sbin/scout-clock' > /etc/sudoers.d/scout-clock
chmod 0440 /etc/sudoers.d/scout-clock
visudo -cf /etc/sudoers.d/scout-clock
systemctl daemon-reload
systemctl enable --now scout-clock.service scout-clock-save.timer
if [ -n "${1:-}" ]; then /usr/local/sbin/scout-clock set "$1"; else /usr/local/sbin/scout-clock save; fi
echo "installed. rtc0: $(cat /sys/class/rtc/rtc0/date) $(cat /sys/class/rtc/rtc0/time) UTC"
