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
| iPhone 17 simulator on a cloud Mac, 5 threads | 0.5-0.6 s | 5.0-5.4 s | 175.240 / 174.998 | 11.209 / 11.348 |
| iPhone 13 Pro, iOS 27.2.1, 6 threads | 0.8 s | 6.7 s | 175.240 / 174.998 | 11.209 / 11.348 |

**Passed** (2026-12-30): same answers as the laptop, heat normal before and after, 259 MB in use afterwards.
Loading the 444 tiles takes 0.8 s. Not measured: peak memory, and heat over many solves in a row.

## C. Pair picker prototype: done

See `ui/pair-picker.md`. Median misses of 1.5 and 2.3 image pixels, with a thumb, on a phone.

## D. Cloud build and screens from files

The trial app is in `app/ios`; `.github/workflows/ios.yml` builds it and `app/ios/trial.sh` tries it. Works in the
simulator, and on an iPhone 13 Pro through TestFlight (2026-12-30), where the user found that matching points "works great".

- The pair picker is drawn by our own SwiftUI renderer from the same files as the web prototype. All seven states
  photographed look right, light and dark, except a cut-off Cancel label, since fixed.
- The touch test passes: both ways of picking, mixing them, undo, drags, pinch and turn.
- A changed label shows 0.1-0.3 s after the file is saved (three tries, no build).
- A change to Swift code takes 5 minutes from push to results, of which the app build is under 2.
- The preview flattens the photo onto the ground once per fit (`Warp.swift`), then moves it like the map picture.
- A tag `trial-<n>` builds for phones and uploads to TestFlight (`app/ios/testflight.sh`), about 3 minutes from tag to
  uploaded. First accepted upload: `trial-2`, 2026-12-30. Apple's cloud signs it, so no certificate is stored.
- From April 2027 Apple takes only builds made with Xcode 27 or later; the cloud Mac now uses the iOS 26.5 SDK.

To do: the gate in `plan.md`, section 9, on a phone.

## E. Sky masks: not in our photos

31 HEIC files from an iPhone 13 Pro (some of them copies), 3147 among them, hold one extra image each: the HDR gain map.
None has a sky mask. This was checked by the names of the stored images, so a mask that an export had removed
would be missed; one photo sent straight from the phone would settle that. Until then, plan on our own
detector plus the user's strokes.
