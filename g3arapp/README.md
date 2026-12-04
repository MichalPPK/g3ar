# G3AR (Thor app)

AR sky gates over the DJI Goggles 3's live feed, run from the Thor's main screen. Split out of G3Link
on 2026-12-04 so the AR has its own launcher icon. One screen; the Thor's second screen is left alone.

**Start AR** does the whole setup, each step only if needed:
1. Root: if the goggles are in stock USB mode, sends DJI Assistant's handshake and the 07/64 root command
   over the DUML interface, then waits for them to come back with root adb (runtime only; a goggles
   restart undoes it).
2. SELinux permissive: the same verified-kernel check as `..\reroot-goggles.ps1`. An unknown kernel or a
   pointer mismatch means no write and no start.
3. Deploy: pushes `g3ar`, `g3ar.sh` and `g3arhook.so` from the APK when their md5 differs. The course,
   best lap and `flights\` on the goggles are kept.
4. Start: `g3ar.sh 600` detached (10 beeps in the goggles, then 10 minutes of AR). It refuses if g3view,
   g3st3d or g3ar already has the goggles' display.

The other buttons talk to the running g3ar (`g3ar cmd drop 0 | drop 15 | clear | bugs | race`). **Stop AR**
kills g3ar, and `g3ar.sh` puts DJI's services back. The map polls `status.txt` twice a second while the
app is in front, and lets go of the goggles' adb when it isn't (so Asymmetric's link can have it).

**Live view** shows what the pilot sees (drone video, DJI's HUD and the AR) from `g3cap` on the goggles:
it dumps the display's writeback plane (plane 7, 1920x1080) into tmpfs, halves it and streams JPEGs over the
app's adb link. On the Thor it runs by itself on the second screen while the app is open; on a one-screen
device the **Live view** button swaps the map for it. About 7 frames a second (the driver's dump takes
110-130 ms per frame), fine for watching, too slow and too late to fly from. Reading only the needed pixels
straight from the display buffer could make it several times faster. Needs root adb (Start AR first).

There is no USB auto-launch filter: plugging in the goggles never pulls G3AR over Asymmetric.

## Build and install

```
pwsh -File g3arapp\build.ps1        # rebuilds ..\g3ar first, bundles its out\ files -> g3arapp\out\g3ar.apk
adb -s e5615a53 install -r g3arapp\out\g3ar.apk
```

The APK carries whatever `g3ar\src` holds at build time: rebuild after changing g3ar or `g3ar.sh`.

## Status

- 2026-12-04: built, installed, opens on the Thor's main screen. The root/start path is the code G3Link
  already ran from the Thor, but this app's run of it is not tested yet (goggles were on the PC).
- Rebuilt with g3ar at 25d5b27: g3ar.sh stops dji_arhome before restarting dji_glasses, and DJI's HUD
  stayed up in 5 of 5 linked test runs. Rob's next AR flight is the final check (`..\g3ar\README.md`).
