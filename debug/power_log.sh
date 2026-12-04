#!/bin/bash
# Logs the Jetson's power rails (INA3221), temperature and load once a second,
# from boot, to /var/log/scout_power/<boot time>.csv. Each line is flushed to
# disk at once, so the last seconds before a freeze survive the watchdog reset.
# Runs as root (the sensors are root-only) from scout-power-log.service.
OUT=/var/log/scout_power
KEEP=30                      # boots to keep
mkdir -p "$OUT"
ls -1t "$OUT"/*.csv 2>/dev/null | tail -n +$((KEEP + 1)) | xargs -r rm -f
F="$OUT/$(date +%Y%m%d_%H%M%S).csv"

# Find every labelled INA3221 channel (VDD_IN, VDD_CPU_GPU_CV, VDD_SOC on the NX).
names=(); volt=(); curr=()
for h in /sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*; do
  for l in "$h"/in*_label; do
    [ -e "$l" ] || continue
    n=${l##*/in}; n=${n%_label}
    [ -e "$h/curr${n}_input" ] || continue
    names+=("$(cat "$l")"); volt+=("$h/in${n}_input"); curr+=("$h/curr${n}_input")
  done
done

hdr="time,uptime_s"
for n in "${names[@]}"; do hdr+=",${n}_mV,${n}_mA"; done
hdr+=",max_temp_mC,load1,usb_l515"
echo "$hdr" > "$F"; sync "$F"

while true; do
  line="$(date +%H:%M:%S),$(cut -d' ' -f1 /proc/uptime)"
  for i in "${!names[@]}"; do
    line+=",$(cat "${volt[$i]}"),$(cat "${curr[$i]}")"
  done
  t=$(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | sort -n | tail -1)
  # 8086:0b64 = L515; records when the camera drops off the bus
  cam=$(grep -l '^0b64$' /sys/bus/usb/devices/*/idProduct 2>/dev/null | wc -l)
  line+=",$t,$(cut -d' ' -f1 /proc/loadavg),$cam"
  echo "$line" >> "$F"
  sync "$F"
  sleep 1
done
