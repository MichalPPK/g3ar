#!/system/bin/sh
# Run g3ar over the live feed, then ALWAYS put DJI's services back as they were.
#   g3ar.sh [seconds] [f_px_per_rad] [delay_ms]
# 1. dji_glasses is restarted by hand with g3arhook.so (telemetry tap); the UI blinks once.
# 2. dji_arhome is stopped so plane 6 is free (the live video and DJI's UI keep running).
# 3. g3ar draws until the time is up, then stock dji_glasses and dji_arhome are restarted.
# Bench only for now: never run this in flight.
D=/data/local/tmp/g3ar
LOG=$D/g3ar.log
SECS=${1:-120}
{
  echo "=== $(date +%T) g3ar.sh $*"
  for p in g3view g3st3d g3ar; do
    if [ -n "$(pidof $p)" ]; then echo "refusing: $p is running (another display program)"; exit 1; fi
  done
  P=$(pidof dji_glasses)
  if [ -z "$P" ] || ! grep -q g3arhook /proc/$P/maps 2>/dev/null; then
    runcon u:r:init:s0 /system/bin/setprop ctl.stop dji_glasses
    sleep 1
    kill $(pidof dji_glasses) 2>/dev/null
    LD_PRELOAD=$D/g3arhook.so setsid /system/bin/dji_glasses -g -f </dev/null >/dev/null 2>&1 &
    sleep 3
  fi
  P=$(pidof dji_glasses)
  echo "dji_glasses pid $P, hooked: $(grep -c g3arhook /proc/$P/maps 2>/dev/null)"
  runcon u:r:init:s0 /system/bin/setprop ctl.stop dji_arhome
  sleep 1
  $D/g3ar "$SECS" "$2" "$3"
  echo "g3ar exit $?"
  runcon u:r:init:s0 /system/bin/setprop ctl.start dji_arhome
  kill $(pidof dji_glasses) 2>/dev/null
  sleep 1
  runcon u:r:init:s0 /system/bin/setprop ctl.start dji_glasses
  sleep 2
  echo "=== $(date +%T) restored: glasses=$(getprop init.svc.dji_glasses) arhome=$(getprop init.svc.dji_arhome)"
} >> $LOG 2>&1
