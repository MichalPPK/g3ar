# g3ar: AR over the live DJI feed (spike, 2026-12-04)

Goal (Rob): fly a real **DJI Avata 2** through virtual sky gates (all under 200 ft / 61 m), and later
shoot a centipede in the sky that breaks apart like the Asymmetric (StrikeSim) bugs. The gates are
purely virtual, so absolute GPS error doesn't matter. What matters is that they stay put while the drone
moves: smooth attitude, low lag and a correct camera model.

## What the spike proved

**1. We can draw over the live feed.** The display has three layers on VOP 0:

| Plane | What | Order (higher is on top) | Owner |
|---|---|---|---|
| 4 | live video, NV12 | 0 | `dji_media_server` |
| 6 | gfx1, ARGB, per-pixel alpha | 1 | `dji_arhome` (nearly idle) |
| 5 | DJI UI / OSD, ARGB | 2 | `dji_glasses` |

- `src/g3ar_probe.c` took plane 6 with **only `dji_arhome` stopped**. `dji_glasses` and the video kept
  running.
- It drew a green square and a half-transparent bar at about 88 fps. Rob saw them in front of the live
  Avata feed: "works perfect".
- `dji_arhome` is restarted afterwards. What it does normally is not known yet; no visible loss so far.
- **`/proc/display/plane` is not a reliable "is video live" check.** Plane 4 said "no input frame"
  while Rob was watching live video.

**2. Telemetry is on DJI's internal bus.** `dji_glasses` receives it over a unix socket (fd 10 at the
time of the test) with `recvfrom`. Each frame has a 24-byte little-endian header:

`21 12 ad de` (magic) | u8[4] dst | u8[4] src | u32 seq | u16 cmd_id | u16 cmd_set | u32 payload length | payload

| cmd_set/id | From | Rate | What |
|---|---|---|---|
| 03/43 | FC (`000e0000`) | 10 Hz | OSD general: lon, lat (double, rad), height (int16, 0.1 m), vgx/vgy/vgz (int16, 0.1 m/s), pitch/roll/yaw (int16, 0.1 deg) |
| 04/05 | gimbal (`00040000`) | 10 Hz | unit quaternion w,x,y,z (4 floats at payload offset 24); its yaw frame differs from the FC's |
| 03/44 | FC | 2 Hz | home point / more position (not decoded) |
| 0a/03 | `000e0000` | 20 Hz | unknown, 4 bytes |

A capture of the whole bus with rates: `tools/bus_tally.py`. A decode of the FC and gimbal messages:
`tools/telemetry_decode.py` (position as metres from the first fix only; never log coordinates).

```
adb -s 987654321ABCDEF shell 'timeout 8 strace -f -tt -p $(pidof dji_glasses) -e trace=recvfrom -xx -s 400 -o /data/local/tmp/st.txt'
```

## Axis test by hand (2026-12-04, drone on the bench, props off)

| Movement | FC 03/43 | Gimbal 04/05 quaternion (as Euler) |
|---|---|---|
| Turn left about 100° and back | heading drops 108° → 8° → 115°: degrees, clockwise-positive like a compass | yaw tracks the FC within about 3° |
| Nose down about 45° | pitch reaches −43°: nose down is negative | pitch stays at 0°: the tilt gimbal holds the camera level |
| Roll left about 60°, then right (timed test, three times) | **left is negative** (−60°), right is positive (+54°) | roll matches within about 5°: the camera rolls with the body |

- **Draw AR from the gimbal quaternion, not the airframe attitude.** It is what the camera actually
  points at: body pitch is cancelled out, while yaw and roll follow the body.
- **Gimbal yaw and FC heading do not share a reference.** The offset was 83°, then about 0°, then about
  250° in different captures. While the drone sat still, the FC heading once jumped 23° and the gimbal yaw
  didn't move. So the FC heading is compass-referenced (north, but jumpy indoors) and the gimbal yaw is
  gyro-referenced (smooth, arbitrary zero). Plan: use the gimbal quaternion for motion, and pull its yaw
  offset slowly towards the FC heading (a complementary filter, time constant of a few seconds), so the
  gates stay anchored to north and GPS.
- Still to do: how the video horizon matches roll (Horizon Steady / RockSteady can level the picture
  electronically), and the gimbal in Manual mode, where the camera may be locked to the body.

## Live AR loop (2026-12-04, works on the bench)

`g3ar.sh [seconds] [f_px_per_rad] [delay_ms]` (on the goggles, in `/data/local/tmp/g3ar`):
1. restarts `dji_glasses` by hand with `g3arhook.so`, which wraps libc `recvfrom` and copies 03/43 and
   04/05 to the abstract socket `@g3ar` (the UI blinks once);
2. stops `dji_arhome` and runs `g3ar`, which draws a 4 m gate 20 m ahead (anchored where the camera
   pointed at the first gimbal sample) and the horizon on plane 6 at 100 fps. The model is an
   equidistant fisheye (f = 814 px/rad, 155° across the diagonal), and the attitude is drawn 80 ms in
   the past, blended between the 10 Hz samples. A red square top-left means no gimbal data for 1 s;
3. always restores stock `dji_glasses` and `dji_arhome`. It refuses to start while g3view, g3st3d or
   g3ar is running.

Rob (11:57): "it worked", the gate stayed level and slid sideways as he turned the drone.
**Pinning test (12:10):** the gate was anchored on a real object, and it held through fast panning and
through tilting the gimbal. So f = 814 px/rad and an 80 ms delay are about right as they are.

## Position-anchored gates (built 2026-12-04, bench-tested without GPS)
- **Position:** NED metres from the first GPS fix (03/43 lat/lon/height), blended between the 10 Hz
  fixes at the same 80 ms delay. Past the newest fix it runs on the FC velocities for up to 0.2 s
  (assumed vgx/vgy/vgz = north/east/down; not yet checked).
- **Yaw:** the gimbal quaternion turned by an offset that is pulled towards the FC compass heading with
  a 5 s time constant. Samples with |pitch| > 60° are skipped.
- **Gates:** 4 m squares, any number up to 32, in `course.txt` (lat lon in radians, height above
  take-off, heading). They survive a restart. Logs print metres only.
- **Drop:** `g3ar.sh drop [m]` places a gate m metres (default 15) ahead of the camera, level, facing
  away from you, centre at the drone's height (at least 2 m). It is refused with no GPS, with the camera
  straight up or down, or with the gate top above 61 m. `g3ar.sh clear` removes every gate.
- **Indicators:** red square top-left = no gimbal data for 1 s; orange = no GPS position for 1.5 s.
- **Bench mode** `G3AR_BENCH=1` (indoors, where the FC sends lat/lon 0): the drone stands at a made-up
  origin with its real height and attitude, and gates go to `bench_course.txt`, never the real course.
  12:19: a drop placed gate 1, 5 m ahead, and it was saved. Rob did not see that run.
- **Beep countdown:** every run starts with 9 short beeps and a long 10th (Rob looks after it) and ends
  with two beeps. The buzzer is `test_buzzer -c 2500 30 <ms>`; event0 on the Goggles 3 has no beeper.

## In-flight drop button (FPV Remote 3, wired 2026-12-04)
Rob flies the Avata 2 with the **FPV Remote 3**. Its stick packets pass through `dji_gfsk_agent` on
the way to the drone, but restarting that service with a hook would drop the RC link, so the drop
button is read from what `dji_glasses` already receives (the `g3arhook.so` tap):
- **06/05 from the RC (src `030e0000`)**, 25 bytes, sent only on a change: **byte 12 = `0x80` while
  held**, `00` on release. Seen 2026-12-04 12:31 (`btn.txt`, strace).
- **Wired:** a short press (under 0.8 s) of start/stop drops a gate **where the drone is** (log line
  `button`). First walk (12:41) it dropped 15 m ahead: Rob walked to where he had pressed and the gate
  was still ahead of him. The log shows GPS tracked the walk (about 10 m of movement, 10 Hz), so the
  position is fine; it was the 15 m. `g3ar.sh drop` with no distance now means here as well.
- Rob pressed start/stop 3 times, then record 3 times; 06/05 fired 5 times. Not yet known whether
  record also sets that bit, so a record press may drop a gate too. Rob doesn't use start/stop in
  Manual mode; in Normal mode it does something, so check against the flight mode before real flights.

## Pocket control: G3Link on the Thor
Goggles on the Thor's USB (instead of the laptop), Thor in a pocket. G3Link's second row of buttons:
**AR start (10 min)** (runs `g3ar.sh 600`, with the 10-beep countdown), **Drop gate HERE**, **Drop 15 m ahead**,
**Clear gates**, **AR stop** (SIGTERM to g3ar; the launcher then restores DJI's services and beeps twice),
**AR log** (last 12 lines). Tap the USB permission dialog once when G3Link opens.

Still to do: gate pass detection and lap times, and the centipede.

## Game layer (built 2026-12-04, replay-tested on the PC, not flown yet)
The logic and drawing moved into `src/g3ar_core.c` (no DJI libraries); `src/g3ar.c` is the goggles
side (display plane, sockets, buzzer, recorder). The same core runs on the PC in `tools/g3ar_replay`.
- **Flight recorder:** every run writes `flights/<date>-<time>.g3r` on the goggles: gimbal quaternion,
  FC fixes as metres from the first fix (never coordinates), button presses, commands, passes, laps and
  bug kills. Pull one with `adb pull /data/local/tmp/g3ar/flights/...` and replay it:
  `tools\out\g3ar_replay.exe flight.g3r --shot 30,60` (PPM frames over grey; build with
  `toolsuild_replay.ps1`). `tools\synth_flight.py` makes a test flight: 3 dropped gates, 4 laps,
  the centipede.
- **Passes and laps:** a pass is the drone crossing a gate's plane inside the square plus 1.5 m (GPS
  error), in order. Gate 1 starts the lap; back through gate 1 after the others ends it. A short
  chirp per gate, two at the end of a lap, three for a best lap. The best lap and its path go to
  `course.txt.best` (metres from gate 1); dropping or clearing gates forgets them. `G3AR_BEEPS=0` mutes.
- **HUD:** a 5x7 font: lap time and best at the top, next gate and its distance, bugs left, and the
  height in feet on the right (red over 180 ft).
- **Next gate:** bright and thick with its number above; the one after is medium, the rest dim. An
  arrow at the screen edge points to the next gate when it is out of view.
- **Ghost:** a purple dot with a short trail flies your best lap alongside you.
- **Centipede** (`g3ar.sh bugs`, or "Bugs!" on the Thor): 12 see-through segments circling a 24 m loop
  that starts 15 m ahead, at your height (8 to 45 m), bobbing 1.5 m. A segment dies when you fly
  within 3 m of it, or when it stays in the centre crosshair (5.7 deg cone, 60 m) for 0.4 s. Each kill
  splits the chain and the rear part turns round; the rest speed up. An arrow points to the nearest.
- **Spotter map** (G3Link "Map"): a top-down view of the gates, the drone and the bugs, from
  `status.txt` twice a second. It holds one adb connection only while it is open.
- **Gate size:** a course line can end with a size in metres (`lat lon height heading size`); without
  it a gate is 4 m. Rob's ring (2026-12-04): 5 gates of 8 m, 400 ft across, 170 ft up, centred on his
  house gate, fly clockwise from gate 1 at the north. In the replay, flying 4.5 m off the centres
  still counted every 8 m gate and none of the 4 m ones.
- G3Link's AR rows: start, drop here, drop 15 m ahead, clear, stop / Bugs!, reset lap, Map, AR log.

## Outdoor walk test (test card)
The goggles are on a USB tether, but the drone link is wireless, so only the drone has to move.
Two ways (Rob, 12:27: "how am I supposed to run with the drone and have the tethered goggles on my face?"):
- **A. Helper:** Rob sits at the laptop with the goggles on; a helper carries the drone (props off).
- **B. No laptop:** start the run, then pull the USB cable. g3ar keeps running on the goggles until
  the time is up (runtime root lasts until a restart); `G3AR_AUTODROP` places the gate by itself.

Outdoors with a clear sky; props off.
1. Power the drone and wait for GPS (DJI's OSD shows satellites, at least 10).
2. Start, with the camera pointed along an open line:
   `adb -s 987654321ABCDEF shell "cd /data/local/tmp/g3ar && G3AR_AUTODROP=15 setsid sh g3ar.sh 600 </dev/null >/dev/null 2>&1 &"`
3. 10 beeps; after the 10th, about 9 s later (3 s for DJI's UI, then 5 s), a gate appears 15 m ahead.
   No orange square means the GPS position is OK. For B, pull the cable now.
4. Walk the drone to the gate and through it, then back. Questions: does it stay over the same spot on
   the ground? Does it grow and shrink smoothly, or jump with the GPS? Does it drift as the drone turns
   around (compass)?
5. Lift the drone over your head: the gate should move down a little.
6. Two beeps = the run is over and DJI's normal screen is back.
Logs: `/data/local/tmp/g3ar/g3ar.log` (metres only).

## Open, in order

0. **DJI's HUD can vanish during an AR run (safety).** With the drone linked, the restarted, hooked
   `dji_glasses` (it draws DJI's HUD on plane 5) sometimes clears that layer about 10 s in, and it stays
   empty until the run ends and stock is back. Seen 2026-12-04 on Rob's flight and in 1 of 3
   `tools/hud_ab.sh` runs, in both start modes (old adb-shell start and the init-like start that is now
   the default); never in runs that leave `dji_glasses` alone (`G3AR_NOHOOK=1`). Init can't start the
   hooked copy itself: bind mounts fail with EINVAL on this kernel. Next: stop `dji_arhome` *before*
   restarting `dji_glasses` (the hooked copy logs refused connections to `/duss/mb/0x1c06`), capture
   logcat through a bad run, and longer term get telemetry without restarting `dji_glasses`.
   Measure with `tools/hud_check.sh` (white HUD pixels in the bottom strip; 0 = gone). Until fixed, don't
   rely on DJI's HUD during an AR flight.
1. **Video horizon and modes.** See the last bullet above.
2. **Rate.** 10 Hz attitude is coarse for fast FPV turns. Check whether it speeds up when armed or
   flying, and look for angular rates. Otherwise predict between samples, or measure rotation from the
   video itself.
3. ~~Live feed for our process~~: done (`g3arhook.so`).
4. **Camera model.** Avata 2 field of view and fisheye curve; whether stabilisation (RockSteady /
   Horizon Steady) is off.
5. **Lag.** Line up telemetry time with video time (the UI reports about 77 ms display latency).

## Safety rules

- Never stop `dji_glasses` or `dji_media_server` during a real flight. If g3ar crashes, the pilot
  keeps DJI's normal view.
- Never disable display port 7 (DJI's picture uses it).
- `duss_hal_display_close` takes `(dev, &inst)`, not `(inst)` as `g3view\src\g3hal.h` says. The
  one-argument call crashed on exit.
- First real flights: high, slow, open field, a spotter for line of sight, gates under 61 m.

## Build

`pwsh -File build.ps1` builds `out\g3ar_probe` (NDK, links DJI's libs from `..\g3view\g3libs`).
Run on the goggles: stop `dji_arhome`, run `g3ar_probe 20 1`, then start `dji_arhome` again.
