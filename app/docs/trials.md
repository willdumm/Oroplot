# Phase 0 trials

Started 2026-12-30. What each has to show is in `plan.md`, section 10.

## A. Offline map: sizes measured, nothing on a phone yet

A 50 km square, read from the archives' indexes:

| Part | Rainier | Kodiak |
|---|---|---|
| Terrain z5-11, with the whole horizon | 21 MB | 13 MB |
| Terrain z12, 10 km past the edge | 16 MB | 16 MB |
| Terrain z13 | 31 MB | 38 MB |
| Terrain z14, where it exists | 86 MB | none |
| Basemap, z0-14 | 4.8 MB | 1.6 MB |
| **Total to z13** | **73 MB** | **69 MB** |

Terrain is nearly all of it, so the detail choice on the download screen is really a terrain choice. The
basemap file used (Protomaps, North America) stops at z14. Still to do: MapLibre in airplane mode, the local tile server.

## B. The engine on a phone

`terrain-core/crates/mobile-ffi` wraps the engine for Swift and Kotlin (UniFFI). A recording of two real solves of
photo 3147 (444 tiles, 15 MB, branch `trial-data`) runs the same on every machine.

| Machine | Height search | Location search, 1 km | Yaw | Misfit, px |
|---|---|---|---|---|
| This laptop (i5-6267U), 4 threads | 1.5 s | 19.5 s | 175.240 / 174.998 | 11.209 / 11.348 |
| iPhone | to do: "Engine speed on this phone" in the trial app | | | |

## C. Pair picker prototype: done

See `ui/pair-picker.md`. Median misses of 1.5 and 2.3 image pixels, with a thumb, on a phone.

## D. Cloud build and screens from files

The trial app is in `app/ios`. See `.github/workflows/ios.yml` and `app/ios/trial.sh`.

## E. Sky masks: not in our photos

31 HEIC files from an iPhone 13 Pro (some of them copies), 3147 among them, hold one extra image each: the HDR gain map.
None has a sky mask. This was checked by the names of the stored images, so a mask that an export had removed
would be missed; one photo sent straight from the phone would settle that. Until then, plan on our own
detector plus the user's strokes.
