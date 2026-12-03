#!/usr/bin/env bash
# LAPTOP: copy the laptop's time to the Jetson (needs ~/scout_clock/setup_clock.sh installed once on the Jetson).
ssh -o ConnectTimeout=8 nvidia@${JETSON:-192.168.55.1} "sudo -n /usr/local/sbin/scout-clock set $(date -u +%s)"
