# G3AR: AR race gates in the DJI Goggles 3

Virtual race gates drawn into the live feed of a **DJI Goggles 3**, flown with a real **DJI Avata 2**.
The gates are anchored to GPS positions, so they stay put in the sky while you fly through them. There's a
lap timer, a ghost of your best lap and an optional swarm of bugs to shoot. The drawing goes into the goggles'
own display, so it also shows up in the goggles' DVR recording.

An Android app (**G3AR**, tested on an AYN Thor) roots the goggles over USB, pushes the goggles-side
program and starts it. It also shows a live view of what the pilot sees.

> Unofficial hobby project, not affiliated with or endorsed by DJI. It roots your goggles (runtime only:
> a restart puts them back to stock) and switches SELinux to permissive on known kernels only. Use at your
> own risk. Fly where it is legal, keep line of sight or a spotter, and stay under your local height limit.

## What's here

| Folder | What |
|---|---|
| `g3ar/` | Goggles side (C, NDK arm64): `g3ar` renderer on display plane 6, `g3arhook.so` telemetry tap (LD_PRELOAD into `dji_glasses`), `g3ar.sh` launcher that always restores DJI's services, `g3cap` live-view grabber. Notes on how the goggles work: `g3ar/README.md`. |
| `g3arapp/` | The Android app: root (DUML 07/64), SELinux, deploy, start/stop, drop and clear gates, spotter map, live view. Plain Android SDK build, no Gradle. See `g3arapp/README.md`. |

## Build (Windows, PowerShell 7)

Needs the Android SDK with an NDK, build-tools, platform 34 and cmake 3.22.1, plus a JDK 17, git, Python 3 and adb.

```
pwsh -File g3ar\tools\fetch_deps.ps1     # pulls DJI's libduml_hal.so / libduml_fb.so from YOUR rooted goggles,
                                         # builds libjpeg-turbo 3.1.1 for arm64 -> deps\
pwsh -File g3arapp\build.ps1             # builds g3ar, bundles it -> g3arapp\out\g3ar.apk
adb install -r g3arapp\out\g3ar.apk
```

DJI's libraries are not in this repo and must never be committed. `fetch_deps.ps1` copies them from
your own goggles, so the goggles must be rooted once first (for example with the app built from a machine
that already has the libs, or any other root adb you have).

## Status

Flown outdoors on 2026-12-04: a 5-gate ring at 170 ft, laps timed, the HUD and the AR both in the
DVR recording, live view on the Thor's second screen at about 7 fps.

## License

MIT, see `LICENSE`. It covers this code only: DJI's libraries and firmware stay DJI's.
