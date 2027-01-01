# Phase 0 trials

Started 2026-12-30. What each has to show is in `plan.md`, section 10.

## A. Offline map: passed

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
basemap file used (Protomaps, North America) stops at z14.

The trial app's "Offline map" screen (`trial-4`) shows 50 km of Kodiak: 67.2 MB of terrain and 1.7 MB of basemap,
made by a script that `save_area` has since replaced (`plan.md`, section 5). MapLibre 7.2.0 reads both files, the fonts and the icons straight from the app.
The `tiles` crate makes contours and slope shading from the same terrain and serves them on localhost.

Its Check button visits eight places, on the iPhone 17 simulator (2026-12-31):

| | First check | After 21 s in the background |
|---|---|---|
| Places complete | 8 of 8 | 8 of 8 |
| Time for each | 0.9-2.1 s | 0.6-1.3 s |
| Tiles made, average time | 106, 22 ms | 85, 23 ms |
| Tile errors, requests to the internet | 0, 0 | 0, 0 |
| Memory | 82 MB | 83 MB |

- The server stops listening when the app leaves the screen and came back at the same address. The simulator doesn't
  take sockets away as a phone may, so only a phone settles this.
- Past the region's edge, shading and contours go on from the coarser terrain, but the basemap stops: no water, no roads.
  The real map needs a drawn edge, or a coarse basemap around the region.
- Faint lines show in the shading where terrain tiles meet.
- Fetch MapLibre with `app/ios/get-map.sh`: Xcode's own download of the package hung for 28 minutes on the cloud Mac.

**On the user's phone in airplane mode** (2026-12-31, `trial-4`): 8 of 8 places complete in 0.7-1.1 s each, 82 tiles made at
26 ms each (slowest 70 ms), no tile errors, no requests to the internet, 211 MB in use, heat normal.
After 36 minutes in the background the server was back in 1 ms at the same address, and again 8 of 8 places completed, in
0.4-1.6 s each, with no errors and the same memory.

**Downloading a region takes about 100 requests, not 2,921.** That is this region's number of tiles, which a download tile by
tile would need one request each for. Read as byte ranges from the big archives, with ranges joined until 5% extra is read:

| Part | Tiles | Requests, with the directories |
|---|---|---|
| Terrain z5-12 | 408 | 34 |
| Terrain z13 | 400 | 11 |
| Basemap z0-14 | 2,113 | 55 |

Not measured: battery use.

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

**The gate (`plan.md`, section 9): settled on Swift by the user, 2026-12-31.**

| Change | From edit to seen |
|---|---|
| Label, simulator | 0.05-0.5 s |
| Label, the user's phone over WireGuard, away from home | 0.53 and 0.42 s |
| Swift code, to the cloud simulator's pictures | about 15-20 min for the full run |
| Swift code, to uploaded for TestFlight | 3 min 16 s, 7 min 17 s, 5 min 21 s (`trial-2` to `trial-4`), then Apple's processing, not measured |

Four label changes were made on the phone's connection; it confirmed two, then its connection closed (cause not known).
The times include the mobile connection's delay (44-100 ms there and back).

Not timed: a gesture change until it can be tried on the phone.

The preview slider, Done and Copy results work on the user's phone (2026-12-31).

## E. Sky masks: not in our photos

31 HEIC files from an iPhone 13 Pro (some of them copies), 3147 among them, hold one extra image each: the HDR gain map.
None has a sky mask. This was checked by the names of the stored images, so a mask that an export had removed
would be missed. 3147 sent from the phone through Files (2026-12-31) also holds only the gain map, but it arrived as a
JPEG, so iOS had converted it and this doesn't fully settle it.

**Plan on our own detector plus the user's strokes.** When the app first opens photos from the library (phase 3), have it
list the extra images iOS offers for each, which is the sure test. ProRAW photos are untested.
