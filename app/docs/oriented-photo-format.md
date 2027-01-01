# The oriented photo file

Draft 2, 2026-12-31, approved and built: `terrain-core/crates/engine/src/oriented_photo.rs` (the JSON, its versions, merging, published copies) and
`photo_file.rs` (folder and zip). Web and phone reach it through the `photo_…` calculations in `web/PROTOCOL.md`. It becomes fixed at the end of phase 1,
because published files can't be changed afterwards. *New* marks what changed since draft 1.

## The name

Decided by the user, 2026-12-31. A photo whose camera has been solved is an **oriented photo**, in the file and in the app. A photographed or scanned map that has
been placed is a **georeferenced map**. A photo that isn't solved yet is just a photo.

| Candidate | Where it's used | Verdict |
|---|---|---|
| **Oriented photo** | Photogrammetry calls the solved camera the photo's interior and exterior *orientation*; Esri calls collections of such pictures [oriented imagery](https://doc.esri.com/en/arcgis-pro/latest/help/data/imagery/oriented-imagery-dataset.html) | **Chosen.** Weakness: could be read as portrait or landscape |
| Georeferenced photo | GIS, mostly for pictures that lie flat on the map | Too close to the georeferenced maps it has to be told apart from |
| Geotagged photo | Photos with a GPS position | Says less than we have: no direction, no lens |
| Posed photo | Computer vision | People read it as someone posing |
| Monoplot | [Monoplotting](https://weitsicht.readthedocs.io/en/stable/documentation/monoplotting.html) is mapping from one photo | It names the work done with the photo, not the photo |
| Photo overlay | [KML](https://developers.google.com/kml/documentation/photos) | Clashes with map overlays |

Extension: `.orientedphoto`, written out. A short form like `.ophoto` looks like "orthophoto", which is something else.

## What it must do

1. Describe the camera so completely that any program can put a map point on the photo, and the reverse, without our engine.
2. Say what the solve took into account (lens, refraction, elevation data), so a later engine can tell why its answer differs.
3. Keep the user's work, so that the solve can be repeated or improved.
4. *New:* hold many versions of the solution compactly, by many people, and let two copies be merged.
5. Survive versions of the format: an older app must not destroy what a newer one wrote.

*New:* it holds **no drawings**. Routes, points and areas belong to the user's maps in the app, and are drawn on the photo with the camera in this file.

## What exists already

No existing format covers all of it. These cover parts:

| Format | Takes care of | Why not alone |
|---|---|---|
| [OGC GeoPose 1.0](https://docs.ogc.org/is/21-056r11/21-056r11.html) | Position and orientation on the Earth, as JSON. A standard | No lens, no image. Height is above the ellipsoid; elevation data uses sea level |
| [COLMAP camera models](https://colmap.readthedocs.io/en/latest/cameras.html) | Lens: named models with OpenCV's distortion, up to fisheye. Common in photogrammetry | No position on the Earth |
| [STAC perspective imagery](https://github.com/stac-extensions/perspective-imagery) | Both, in a catalogue entry | Marked "Proposal". Lens in mm of a sensor, which photos often don't give; no tangential distortion |
| WSL Monoplotting Tool, `.m_photo` | The same job as ours | The program's own format; I haven't found it described |

**So: a thin file of our own around two existing parts.** GeoPose for the pose and a COLMAP camera model for the lens. Our own part is only what
neither has: the photo, the terrain and air, the evidence, the versions. Other formats are exports.

## The container

A folder while the app works on it, a zip with the extension `.orientedphoto` when shared:

```
oriented-photo.json
photo.heic | photo.jpg       as it came from the camera, never recompressed; may be left out
masks/<id>.png               optional: sky masks
clip.mov                     optional
```

The photo may be missing, for photos whose license forbids copying. Its hash stays, so a reader can recognize the photo when the user has it.

## oriented-photo.json

```json
{
  "format": "oriented-photo", "format_version": 1,
  "id": "0193f1c2-…",
  "title": "…", "captured": "2026-07-14T18:22:05-08:00",

  "image": {
    "file": "photo.heic", "sha256": "…", "width": 4032, "height": 3024,
    "author": "…", "license": "CC-BY-4.0",
    "lens_corrected": "unknown", "crop_of": null
  },

  "current": "q3VbT0xkZ9A",

  "versions": [
    {
      "id": "q3VbT0xkZ9A", "parents": ["Jm41sWc8yHo"], "by": "p2", "at": "2026-12-31T19:02:11Z", "note": "Added two points on the left ridge",
      "camera": {
        "pose": {
          "position": { "lat": 57.745, "lon": -152.935, "h": 887.1 },
          "quaternion": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 }
        },
        "undulation_m": 11.4,
        "lens": { "model": "SIMPLE_PINHOLE", "params": [3029.1, 2016, 1512], "source": "exif-table" },
        "refraction_k": 0.13
      },
      "method": "points", "solver": "s1",
      "evidence": ["aT5kq0PzL1c", "Xw92hEr7uKs", "c8LmD3vYb0E"], "ignored": ["Xw92hEr7uKs"],
      "quality": {
        "status": "accepted", "misfit_px": 11.2, "misfit_width_px": 1024,
        "sigma": { "east_m": 9, "north_m": 14, "up_m": 6, "rot_deg": 0.2, "focal_rel": 0.004 },
        "covariance": null, "other_places": []
      }
    }
  ],

  "evidence": {
    "aT5kq0PzL1c": { "type": "position", "by": "p1", "lat": 57.744, "lon": -152.936, "altitude_m": 871, "altitude_datum": "sea-level", "sigma_m": 9, "sigma_up_m": 14, "source": "exif" },
    "Xw92hEr7uKs": { "type": "point", "by": "p1", "px": [1210.5, 803.0], "lat": 57.7, "lon": -152.9, "height_m": null, "sigma_px": 2, "map_sigma_m": 12 },
    "c8LmD3vYb0E": { "type": "skyline", "by": "p1", "rows": null, "strokes": [], "erased": [], "detector": "classic-1" }
  },

  "people": { "p1": { "id": "0193f1c2-…", "name": "…" }, "p2": { "id": "0193f1d0-…", "name": "…" } },

  "solvers": {
    "s1": {
      "engine": "0.1.0", "settings": {}, "geoid": "EGM2008",
      "terrain": [{ "name": "Mapterhorn planet", "url": "…", "version": "…", "encoding": "terrarium", "max_zoom": 12, "datum": "EGM2008" }]
    }
  },

  "capture": {
    "make": "Apple", "model": "iPhone 13 Pro", "lens_model": "…", "focal_mm": 5.7, "focal_35mm": 26, "digital_zoom": 1,
    "app_camera": false, "intrinsics": null, "distortion_table": null, "readout_s": null, "stabilised": null
  }
}
```

The numbers are only for illustration. Evidence types: `position`, `heading`, `gravity`, `point`, `ridge`, `skyline`, `mask`, `hint`.

## Versions

*New.* A version is one answer to "where was this camera and how did it look", with who gave it, when, and from what evidence.

- **A version never changes.** An edit makes a new one that names its parent. A moved control point is a new point; the old version keeps the old one.
- **Evidence is stored once** and versions refer to it by ID. Ten people who each add a point to the same skyline don't store the skyline ten times.
  `ignored` lists items that were there but deliberately not used, so a doubtful point can be switched off without losing it.
- **Every version is complete:** its camera can be used without reading any other version. So a simple reader takes `versions` where
  `id` equals `current`, and is done.
- **IDs are random,** 64 bits as 11 characters, so two people offline don't make the same one.
- **Merging two copies** of the same photo (same `id`) is putting both lists together by ID. Nothing can conflict, because nothing with an ID
  ever changes. Two versions with the same parent simply stand beside each other. `people` and `solvers` get new short keys where needed.
- **`current` is a choice, not a fact.** After a merge the user's own choice stays, and the app says that there are newer versions.
  The same goes for the title. An app may average or re-solve from everyone's points; that is then a new version with several parents.
- **Names are claims.** The file doesn't prove who made a version. A server can add that.
- **Thinning out** is allowed when the user asks: remove versions, then evidence that no version uses. A parent that is no longer there is not an error.

**Size.** Simulated with ten points at the start and one added per version, dropping an old one half of the time, zipped:

| Versions | Shared evidence, as here | Each version with its own copy |
|---|---|---|
| 1 | 0.8 KB | 0.7 KB |
| 10 | 2.1 KB | 2.0 KB |
| 100 | 15 KB | 18 KB |
| 1,000 | 173 KB | 3,765 KB |

So the history is small beside a photo of a few MB. Sharing the evidence pays off mainly in long histories, and with skylines, which are larger than points
and not in this test.

### Rules that remove the usual ambiguities

- **Pixels** are those of the upright photo at full size. The top-left *corner* is (0, 0), so the first pixel's centre is
  (0.5, 0.5). COLMAP and our engine both do this; plain OpenCV puts the centre at (0, 0). The lens is for the size in `image`.
- **Camera axes:** x right, y down, z forward. The quaternion turns camera axes into east, north, up at the position.
  GeoPose leaves the choice of the object's own axes to the application, so the file format has to say it.
- **No yaw, pitch, roll in the file.** GeoPose's yaw turns the other way from a compass bearing and starts at east, so
  two correct readers could disagree. The app shows bearings; it works them out.
- **Height:** GeoPose wants height above the ellipsoid, the terrain has height above the sea. The file gives the first *and*
  the difference it was made with, so terrain height is exactly `h - undulation_m`, whatever geoid model a reader has.
- **Bending of light:** a point at ground distance `d` appears higher by `refraction_k · d² / 2R`, with R the radius of the Earth there. Add that to
  the "up" of the point, seen from the camera, before turning it into camera axes. A point's height gets the same `undulation_m` added as the camera's.
- **Lens:** any COLMAP model name with its parameters in COLMAP's order. We write `SIMPLE_PINHOLE`, or `FULL_OPENCV`
  when there is distortion (our k1, k2, p1, p2, k3, then three zeros). A reader that doesn't know a model must refuse the
  file, not ignore the distortion.
- **Unknown is `null`, never 0.** Zero distortion means that someone established it.
- **Unknown fields are kept** when an app saves a file that it opened. A change of meaning raises `format_version`.

## What can influence the fit, and where it is

| Influence | Where | Does the engine use it now? |
|---|---|---|
| Focal length | `camera.lens` | Yes; can be refined |
| Lens centre off the image centre, unequal pixel sides (old prints, scans, crops) | `camera.lens` | Yes, when given; not refined |
| Radial and tangential distortion | `camera.lens` | Yes, when given; not refined. Not in the clip and pair solves |
| Fisheye and very wide lenses | `camera.lens`, other models | No |
| Photo already straightened by the phone or an editor | `image.lens_corrected` | No |
| Crop or resize after the shot | `image.crop_of` | In the EXIF focal length only |
| Bending of light in the air | `camera.refraction_k` | Yes, always 0.13 |
| Curve of the Earth | Not stored; follows from the position | Yes |
| Elevation data: which, how detailed, which version | `solvers` | Yes, but its version isn't known today |
| Difference between ellipsoid and sea level | `camera.undulation_m` | A half-degree EGM2008 grid is in the phone engine: 0.22 m typical error, 6.5 m at worst |
| Rolling shutter, from a moving plane or boat | `capture.readout_s` | No |
| Stabilisation, which moves the lens centre from shot to shot | `capture.stabilised`, `intrinsics` | No |
| Accuracy of position, heading, gravity | `evidence` items | Partly |
| How sure the result is | `quality`, in each version | Partly: one position figure and other places |

Both gaps that this table showed in the engine are closed since 2026-12-31: the operations accept the file's `lens` as it
is and refuse a model they can't represent, and the phone engine has the geoid grid to write `h` and to read phone heights.

A wrong lens doesn't show in the misfit. In a synthetic test, a lens centred 29 px off the middle of a 512 px image, solved as
a plain view angle, fitted to 0.2 px with a heading 3.7° off. So `lens.source` matters: a guessed lens limits what a good
misfit proves.

## Photos taken in the app

The app's own camera is the best source for much of this. It can ask iOS for:

- the lens data and distortion table where the phone delivers them; stored raw in `capture`, and fitted to the lens model
- gravity, heading and position with accuracies, at the moment of the shot
- a sky mask, where the phone makes one; stored in `masks/` with a `mask` item in `evidence` that names its supplier

Which phones and modes deliver which has to be tried on a phone. All of it is optional.

## Sharing and publishing

The file can say more than the user intends, and so can the photo's own metadata. A published copy, by default:

- has the current version, and the earlier ones only if the user includes them, since they carry other people's names;
- keeps control points, ridges, skylines, masks and hints, so that others can improve on it;
- leaves out `capture`, the clip, evidence that came from the phone (`position`, `heading`, `gravity`), and evidence or top-level fields that the app doesn't know.
  A version may then name evidence that isn't in the copy; that is not an error;
- holds a photo with its metadata removed, or none. Removing it isn't built yet (phase 5); until then the copy has no photo.

Sharing directly between phones keeps everything, and the share sheet says so.

## Exports

Each is made from one version and never read back as the truth: a bare GeoPose, COLMAP text files, a STAC item with the
perspective fields, KML PhotoOverlay for Google Earth.

## Decided and open

- Decided 2026-12-31 by the user: folder while working and zip when shared; the photo may be left out; no drawings; many versions in one file;
  the name "oriented photo" and the extension `.orientedphoto`.
- Open: nothing.
