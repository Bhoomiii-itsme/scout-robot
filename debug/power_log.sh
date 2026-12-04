#!/bin/bash
# Logs the Jetson's power rails (INA3221), temperature and load once a second,
# from boot, to /var/log/scout_power/boot_<NNNN>_<clock time>.csv (newest = highest number). Each line is flushed to
# disk at once, so the last seconds before a freeze survive the watchdog reset.
# Runs as root (the sensors are root-only) from scout-power-log.service.
OUT=/var/log/scout_power
KEEP=30                      # boots to keep
mkdir -p "$OUT"
# Files are numbered by boot (5 Dec 2026): the Jetson's clock jumps between boots (2000, 2024, real time), so
# date names and `ls -t` put the wrong file first. boot_NNNN_* sorts by name: the last one is this boot.
last=$(ls -1 "$OUT"/boot_*.csv 2>/dev/null | sed -n 's|.*/boot_\([0-9]*\)_.*|\1|p' | sort -n | tail -1)
N=$((10#${last:-0} + 1))
ls -1 "$OUT"/boot_*.csv 2>/dev/null | sort | head -n -$KEEP | xargs -r rm -f
F="$OUT/boot_$(printf %04d $N)_$(date +%Y%m%d_%H%M%S).csv"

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

# Shell built-ins only (5 Dec 2026): the first version started ~15 programs a second (cat, cut, sort, grep, date),
# which also kept polkitd busy (~7 % of a core, 0 % with the logger stopped). Now only sync and sleep run.
zones=(/sys/class/thermal/thermal_zone*/temp)
while true; do
  printf -v line '%(%H:%M:%S)T' -1
  read -r up _ < /proc/uptime; line+=",$up"
  for i in "${!names[@]}"; do
    read -r v < "${volt[$i]}"; read -r c < "${curr[$i]}"; line+=",$v,$c"
  done
  t=0
  for z in "${zones[@]}"; do read -r v < "$z" 2>/dev/null && [ "${v:-0}" -gt "$t" ] && t=$v; done
  # 8086:0b64 = L515; records when the camera drops off the bus
  cam=0
  for p in /sys/bus/usb/devices/*/idProduct; do read -r v < "$p" 2>/dev/null; [ "$v" = 0b64 ] && cam=$((cam + 1)); done
  read -r l1 _ < /proc/loadavg
  line+=",$t,$l1,$cam"
  echo "$line" >> "$F"
  sync "$F"
  sleep 1
done
