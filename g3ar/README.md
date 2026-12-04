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

## Next: position-anchored gates
The bench version uses rotation only (the gate stays 20 m ahead of the drone). To make gates real:
1. Local NED position from 03/43 (lat/lon to metres from an origin, height), predicted between the
   10 Hz samples with the velocities.
2. Gates as fixed NED points with a heading; draw the vector from the drone to each corner.
3. Yaw: gimbal quaternion for motion, its offset pulled slowly towards the FC compass heading.
4. "Drop gate here": hover, press a button (RC3 button through the gfsk hook, or a goggles key), and a
   gate is saved at the drone's position and heading, capped at 61 m. Gates go in a small course file.
5. Walk test outdoors (GPS): carry the drone towards a dropped gate, then fly high and slow.

## Open, in order

1. **Video horizon and modes.** See the last bullet above.
2. **Rate.** 10 Hz attitude is coarse for fast FPV turns. Check whether it speeds up when armed or
   flying, and look for angular rates. Otherwise predict between samples, or measure rotation from the
   video itself.
3. **Live feed for our process.** strace is spike-only. Planned: an `LD_PRELOAD` shim in `dji_glasses`
   that wraps libc `recvfrom` and copies the magic-tagged frames to an abstract socket (as `g3hook` does
   for the sticks). This needs `dji_glasses` restarted by hand with the shim.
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
