#!/system/bin/sh
# Run g3ar over the live feed, then ALWAYS put DJI's services back as they were.
#   g3ar.sh [seconds] [f_px_per_rad] [delay_ms]
# 1. dji_glasses is restarted by hand with g3arhook.so (telemetry tap); the UI blinks once.
# 2. dji_arhome is stopped so plane 6 is free (the live video and DJI's UI keep running).
# 3. g3ar draws until the time is up, then stock dji_glasses and dji_arhome are restarted.
# Flown since 2026-12-04 (high, slow, line of sight). If g3ar dies, the pilot keeps DJI's normal view.
#   G3AR_NOHOOK=1 g3ar.sh ...  leave dji_glasses alone (no telemetry; with G3AR_TEST=1 for a test card)
#   g3ar.sh drop [metres_ahead] | clear | bugs | race   (talk to a running g3ar)
D=/data/local/tmp/g3ar
LOG=$D/g3ar.log
case "$1" in drop|clear|bugs|race) exec $D/g3ar cmd "$@" ;; esac
SECS=${1:-120}
# The goggles' buzzer, as DJI's set_buzzer.sh drives it: test_buzzer -c 2500 30 <ms>.
# (event0 is only gpio_keys on the Goggles 3, so test_beeper.sh's sendevent does nothing.)
beep() { test_buzzer -c 2500 30 $1 >/dev/null 2>&1; }
{
  echo "=== $(date +%T) g3ar.sh $*"
  for p in g3view g3st3d g3ar; do
    if [ -n "$(pidof $p)" ]; then echo "refusing: $p is running (another display program)"; exit 1; fi
  done
  # Countdown for Rob: 9 short beeps, then a high long 10th; the test starts right after it.
  i=1; while [ $i -le 9 ]; do beep 150; sleep 0.4; i=$((i+1)); done
  beep 700
  P=$(pidof dji_glasses)
  if [ -z "$G3AR_NOHOOK" ] && { [ -z "$P" ] || ! grep -q g3arhook /proc/$P/maps 2>/dev/null; }; then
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
  if [ -z "$G3AR_NOHOOK" ]; then
    kill $(pidof dji_glasses) 2>/dev/null
    sleep 1
    runcon u:r:init:s0 /system/bin/setprop ctl.start dji_glasses
  fi
  sleep 2
  echo "=== $(date +%T) restored: glasses=$(getprop init.svc.dji_glasses) arhome=$(getprop init.svc.dji_arhome)"
  # end of test: two low beeps
  beep 300; sleep 0.3; beep 300
} >> $LOG 2>&1
