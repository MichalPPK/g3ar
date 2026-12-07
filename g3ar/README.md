# g3ar: the goggles side

Everything that runs on the DJI Goggles 3 (arm64, built with the NDK), and what we learned about the
goggles to make it work. The Android app in `../g3arapp` deploys and drives these files. You can also
run them by hand over root adb.

| File | What |
|---|---|
| `src/g3ar.c`, `src/g3ar_core.c` | `g3ar`, the AR renderer. The game logic and drawing live in `g3ar_core.c` with no DJI libraries, so the PC replay tool shares them. |
| `src/g3arhook.c` | `g3arhook.so`: an LD_PRELOAD tap inside `dji_glasses` that copies telemetry to g3ar |
| `src/g3ar.sh` | The launcher: hooks `dji_glasses`, runs g3ar, and **always** restores DJI's services afterwards |
| `src/g3cap.c` | `g3cap`: a live-view grabber that streams the composed screen as JPEGs |
| `src/g3ar_probe.c` | The first spike: a test square on plane 6 |
| `src/g3hal.h` | Minimal declarations for DJI's display HAL (`libduml_hal.so`) |
| `tools/` | Telemetry decoders, the flight replay, HUD checks, the dependency fetcher |

## Build

```
pwsh -File tools\fetch_deps.ps1   # once: DJI's libs from your goggles + libjpeg-turbo -> ..\deps
pwsh -File build.ps1              # -> out\g3ar, g3arhook.so, g3ar.sh, g3cap, g3ar_probe
```

`build.ps1` looks for its dependencies in `$env:G3AR_DEPS`, then `..\deps`, then `..\g3view`.

## Run by hand

Push `out\*` to `/data/local/tmp/g3ar` and `chmod 755` them, then:

```
sh g3ar.sh [seconds] [f_px_per_rad] [delay_ms]   # default 120 s, f = 814 px/rad, 80 ms
sh g3ar.sh drop [metres]                          # drop a gate (no distance = where the drone is)
sh g3ar.sh clear | bugs | race                    # clear gates, start the centipede, reset the lap
```

To keep it running after adb disconnects:
`setsid sh g3ar.sh 600 </dev/null >/dev/null 2>&1 &`. A run starts with 9 short beeps and a long 10th, and
ends with two beeps when DJI's normal screen is back. Log: `/data/local/tmp/g3ar/g3ar.log`.

| Variable | Effect |
|---|---|
| `G3AR_AUTODROP=15` | Drops a gate 15 m ahead once GPS is good |
| `G3AR_BENCH=1` | Indoors (no GPS): the drone stands at a made-up origin; gates go to `bench_course.txt` |
| `G3AR_TEST=1` + `G3AR_NOHOOK=1` | Shows a test card and leaves `dji_glasses` alone (no telemetry) |
| `G3AR_BEEPS=0` | Mutes the pass and lap chirps |
| `G3AR_COURSE=file` | Uses another course file |
| `G3AR_ORDER=late`, `G3AR_HOOKMODE=old` | Older start sequences, kept for A/B tests |

## How it works

### Display planes (VOP 0)

| Plane | What | Z order | Owner |
|---|---|---|---|
| 4 | live video, NV12 (stored tiled in the 1916x1080 mode) | 0 | `dji_media_server` |
| 6 | gfx1, ARGB with per-pixel alpha | 1 | `dji_arhome` (nearly idle) |
| 5 | DJI's UI / OSD, ARGB | 2 | `dji_glasses` |
| 7 | writeback of the composed screen, linear BGRX 1920x1080 | - | read-only |

g3ar stops `dji_arhome` and takes plane 6, so the AR sits between the video and DJI's HUD at about
100 fps. The goggles' DVR records the composed screen, so recordings include the AR.
`/proc/display/plane` is not a reliable "is video live" check: plane 4 has reported "no input frame"
while live video was showing.

### Telemetry

`dji_glasses` receives DJI's internal bus over a unix socket with `recvfrom`. `g3arhook.so` wraps
`recvfrom` and forwards the messages g3ar needs to the abstract socket `@g3ar`. Every frame starts with
a 24-byte little-endian header:

`21 12 ad de` (magic) | u8[4] dst | u8[4] src | u32 seq | u16 cmd_id | u16 cmd_set | u32 payload length | payload

| cmd_set/id | From | Rate | What |
|---|---|---|---|
| 03/43 | FC (`000e0000`) | 10 Hz | OSD general: lon, lat (double, rad), height (int16, 0.1 m above take-off), vgx/vgy/vgz (int16, 0.1 m/s), pitch/roll/yaw (int16, 0.1 deg) |
| 04/05 | gimbal (`00040000`) | 10 Hz | unit quaternion w,x,y,z (4 floats at payload offset 24) |
| 06/05 | RC (`030e0000`) | on change | 25 bytes; byte 12 = `0x80` while start/stop (or record) is held |
| 03/44 | FC | 2 Hz | home point and more position (not decoded) |
| 0a/03 | `000e0000` | 20 Hz | unknown, 4 bytes |

`tools/bus_tally.py` tallies the whole bus from a capture, and `tools/telemetry_decode.py` decodes the FC
and gimbal messages. To capture:
`timeout 8 strace -f -tt -p $(pidof dji_glasses) -e trace=recvfrom -xx -s 400 -o /data/local/tmp/st.txt`

The tap needs `dji_glasses` restarted with LD_PRELOAD. Init can't do that: its service has no setenv,
and bind mounts fail with EINVAL on this kernel. So `g3ar.sh` starts the hooked copy by hand, made to look
like init's copy: init's environment, the `dji_services` SELinux domain, its own session and
oom_score_adj -1000. It stops `dji_arhome` **before** the restart. Stopping it after the restart sometimes
cleared DJI's HUD about 10 s in. `tools/hud_check.sh` counts HUD pixels on plane 5 to check this.

### Axes (measured on the bench, props off)

| Movement | FC 03/43 | Gimbal 04/05 (as Euler) |
|---|---|---|
| Yaw | degrees, clockwise-positive like a compass | tracks the FC within about 3° |
| Nose down | negative pitch | stays at 0°: the tilt gimbal holds the camera level |
| Roll left | negative | matches within about 5°: the camera rolls with the body |

- AR is drawn from the **gimbal quaternion**, because that is where the camera actually points.
- Gimbal yaw is gyro-referenced: it's smooth but its zero is arbitrary. FC heading is compass-referenced:
  it points north but jumps indoors. g3ar turns the gimbal yaw by an offset that is pulled towards the FC
  heading with a 5 s time constant, so gates stay anchored to north and GPS. Samples with |pitch| > 60°
  are skipped.

### Camera and position

- Equidistant fisheye, f = 814 px/rad (155° across the diagonal). The attitude is drawn 80 ms in the
  past and blended between the 10 Hz samples. A gate pinned on a real object held through fast pans and
  gimbal tilts.
- Position is NED metres from the first GPS fix, blended the same way. It runs on the FC velocities for up
  to 0.2 s past the newest fix.
- Coordinates are never logged. Logs and flight recordings hold metres from the first fix only.

### Game

- **Course:** `course.txt` holds up to 32 gates, one per line: `lat lon height heading [size]` (radians,
  metres above take-off). Size defaults to 4 m. The file survives restarts.
- **Drop:** a gate goes at the given distance ahead of the camera, level, at the drone's height (at least
  2 m). It is refused with no GPS, with the camera straight up or down, or with the gate top above 61 m.
- **RC drop:** one short press (under 0.8 s) of start/stop drops a gate where the drone is. The record
  button sets the same bit, so a record press drops a gate too (clear a stray one from the app). A press
  within 1.5 s of a drop is ignored. **Never double-press start/stop in flight:** in Manual mode that is
  DJI's motor start/stop.
- **Passes and laps:** a pass means crossing a gate's plane inside the square plus 1.5 m, in order. Gate 1
  starts the lap, and going back through gate 1 after the others ends it. Each gate chirps; a lap ends with
  two chirps, a best lap with three. The best lap and its path go to `course.txt.best`.
- **HUD:** lap time and best, the next gate and its distance, bugs left, and height in feet (red over
  180 ft). The next gate is bright with its number; the one after is medium and the rest are dim. An arrow
  points to the next gate when it is off screen.
- **Ghost:** a purple dot flies your best lap alongside you.
- **Centipede** (`bugs`): 12 segments circle a 24 m loop 15 m ahead at your height (8 to 45 m). A segment
  dies when you fly within 3 m of it, or when it stays in the centre crosshair (5.7° cone, 60 m) for 0.4 s.
  Each kill splits the chain.
- **Status:** `status.txt` (gates, drone, bugs) is written twice a second for the app's spotter map.
- **Indicators:** a red square top-left means no gimbal data for 1 s; orange means no GPS for 1.5 s.

### Flight recorder and replay

Every run writes `flights/<date>-<time>.g3r`. It holds the gimbal quaternion, FC fixes in metres,
button presses, commands, passes, laps and kills. On the PC:

```
pwsh -File tools\build_replay.ps1
tools\out\g3ar_replay.exe flight.g3r --shot 30,60   # PPM frames over grey; --status for a summary
python tools\synth_flight.py                        # a synthetic test flight
```

### Live view (g3cap)

`g3cap [max_fps 15] [quality 70] [half 1]` dumps plane 7 through `/proc/display/testcmd` into tmpfs. It
halves the frame and writes `"G3CJ"` | u32 LE length | JPEG to stdout. The driver's dump takes
110-130 ms per frame, so it reaches about 7 fps: fine for watching, too slow to fly from.

## Safety rules

- Never stop `dji_glasses` or `dji_media_server` during a real flight. If g3ar crashes, the pilot keeps
  DJI's normal view, and `g3ar.sh` restores the stock services however g3ar ends.
- Never disable display port 7 (DJI's picture uses it).
- `duss_hal_display_close` takes `(dev, &inst)`. The one-argument form crashes.
- Only one program can draw to the display at a time. `g3ar.sh` refuses to start while another one is
  running.
- For first flights: go high and slow, in an open field, with a spotter for line of sight. Keep gates
  under 61 m (200 ft).

## Open

- **Rate:** 10 Hz attitude is coarse for fast FPV turns. Check whether it speeds up when armed, or
  predict between samples.
- **Camera model:** measure the Avata 2's real lens curve, and the effect of RockSteady / Horizon Steady
  on the horizon.
- **Lag:** line up telemetry time with video time (the UI reports about 77 ms display latency).
- **Telemetry without restarting `dji_glasses`.**
- **Faster live view:** read the writeback buffer directly instead of through the dump command.
