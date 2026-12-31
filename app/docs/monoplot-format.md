# The monoplot file

Draft 1, 2026-12-31. A proposal: nothing writes this file yet. It becomes fixed at the end of phase 1, because
published files can't be changed afterwards.

## What it must do

1. Describe the camera so completely that any program can put a map point on the photo, and the reverse, without our engine.
2. Say what the solve took into account (lens, refraction, elevation data), so a later engine can tell why its answer differs.
3. Keep the user's work, so that the solve can be repeated or improved.
4. Hold drawings, and survive versions: an older app must not destroy what a newer one wrote.

## What exists already

No existing format covers all of it. These cover parts:

| Format | Takes care of | Why not alone |
|---|---|---|
| [OGC GeoPose 1.0](https://docs.ogc.org/is/21-056r11/21-056r11.html) | Position and orientation on the Earth, as JSON. A standard | No lens, no image. Height is above the ellipsoid; elevation data uses sea level |
| [COLMAP camera models](https://colmap.readthedocs.io/en/latest/cameras.html) | Lens: named models with OpenCV's distortion, up to fisheye. Common in photogrammetry | No position on the Earth |
| [STAC perspective imagery](https://github.com/stac-extensions/perspective-imagery) | Both, in a catalogue entry | Marked "Proposal". Lens in mm of a sensor, which photos often don't give; no tangential distortion |
| [GeoJSON](https://www.rfc-editor.org/rfc/rfc7946) | Drawings | Only that |
| WSL Monoplotting Tool, `.m_photo` | The same job as ours | The program's own format; I haven't found it described |

**Proposal: a thin file of our own around three existing parts.** GeoPose for the pose, a COLMAP camera model for
the lens, GeoJSON for drawings. Our own part is only what none of them has: the photo, the terrain and air, the evidence.
Other formats are exports.

## The container

A zip, extension `.monoplot`:

```
monoplot.json
drawings.geojson
photo.heic | photo.jpg       as it came from the camera, never recompressed
sky-mask.png                 optional
clip.mov                     optional
```

## monoplot.json

```json
{
  "format": "oroplot-monoplot", "version": 1,
  "id": "0193f1c2-…", "revision": 3,
  "title": "…", "author": "…", "license": "CC-BY-4.0", "captured": "2026-07-14T18:22:05-08:00",

  "image": {
    "file": "photo.heic", "sha256": "…", "width": 4032, "height": 3024,
    "lens_corrected": "unknown",
    "crop_of": null
  },

  "camera": {
    "pose": {
      "position": { "lat": 57.745, "lon": -152.935, "h": 887.1 },
      "quaternion": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 }
    },
    "geoid": { "model": "EGM2008", "undulation_m": 11.4 },
    "lens": {
      "model": "FULL_OPENCV", "width": 4032, "height": 3024,
      "params": [3029.1, 3029.1, 2016, 1512, 0, 0, 0, 0, 0, 0, 0, 0],
      "source": "exif-table"
    },
    "refraction_k": 0.13
  },

  "quality": {
    "status": "accepted", "misfit_px": 11.2, "misfit_width_px": 1024,
    "covariance": { "order": ["east_m", "north_m", "up_m", "rx_deg", "ry_deg", "rz_deg", "focal_rel"], "matrix": null },
    "other_places": []
  },

  "solve": {
    "engine": "0.1.0", "method": "point-search", "settings": {},
    "terrain": [{ "name": "Mapterhorn planet", "url": "…", "version": "…", "encoding": "terrarium", "max_zoom": 12, "datum": "EGM2008" }]
  },

  "evidence": {
    "position": { "lat": 57.744, "lon": -152.936, "altitude_m": 871, "altitude_datum": "sea-level", "sigma_m": 9, "sigma_up_m": 14, "source": "exif" },
    "heading": { "bearing_deg": 175.0, "north": "true", "sigma_deg": 12 },
    "gravity": { "down": [0.01, 0.98, 0.19], "sigma_deg": 0.5, "source": "core-motion" },
    "points": [{ "px": [1210.5, 803.0], "lat": 57.7, "lon": -152.9, "height_m": null, "sigma_px": 2, "map_sigma_m": 12, "used": true }],
    "ridges": [],
    "skyline": { "rows": null, "strokes": [], "erased": [], "detector": "classic-1" },
    "hints": []
  },

  "capture": {
    "make": "Apple", "model": "iPhone 13 Pro", "lens_model": "…", "focal_mm": 5.7, "focal_35mm": 26, "digital_zoom": 1,
    "app_camera": false, "intrinsics": null, "distortion_table": null, "readout_s": null, "stabilised": null
  }
}
```

The numbers are only for illustration.

### Rules that remove the usual ambiguities

- **Pixels** are those of the upright photo at full size. The top-left *corner* is (0, 0), so the first pixel's centre is
  (0.5, 0.5). COLMAP and our engine both do this; plain OpenCV puts the centre at (0, 0).
- **Camera axes:** x right, y down, z forward. The quaternion turns camera axes into east, north, up at the position.
  GeoPose leaves the choice of the object's own axes to the application, so the file format has to say it.
- **No yaw, pitch, roll in the file.** GeoPose's yaw turns the other way from a compass bearing and starts at east, so
  two correct readers could disagree. The app shows bearings; it works them out.
- **Height:** GeoPose wants height above the ellipsoid, the terrain has height above the sea. The file gives the first *and*
  the difference it was made with, so terrain height is exactly `h - undulation_m`, whatever geoid model a reader has.
- **Lens:** any COLMAP model name with its parameters in COLMAP's order. We write `SIMPLE_PINHOLE`, or `FULL_OPENCV`
  when there is distortion (our k1, k2, p1, p2, k3, then three zeros). A reader that doesn't know a model must refuse the
  file, not ignore the distortion.
- **Unknown is `null`, never 0.** Zero distortion means that someone established it.
- **Unknown fields are kept** when an app saves a file that it opened. A change of meaning raises `version`.

## What can influence the fit, and where it is

| Influence | Where | Does the engine use it now? |
|---|---|---|
| Focal length | `lens` | Yes; can be refined |
| Lens centre off the image centre, unequal pixel sides (old prints, scans, crops) | `lens` | Yes, when given; not refined |
| Radial and tangential distortion | `lens` | Yes, when given; not refined. Not in the clip and pair solves |
| Fisheye and very wide lenses | `lens`, other models | No |
| Photo already straightened by the phone or an editor | `image.lens_corrected` | No |
| Crop or resize after the shot | `image.crop_of` | In the EXIF focal length only |
| Bending of light in the air | `refraction_k` | Yes, always 0.13 |
| Curve of the Earth | Not stored; follows from the position | Yes |
| Elevation data: which, how detailed, which version | `solve.terrain` | Yes, but its version isn't known today |
| Difference between ellipsoid and sea level | `geoid` | A half-degree EGM2008 grid is in the phone engine: 0.22 m typical error, 6.5 m at worst |
| Rolling shutter, from a moving plane or boat | `capture.readout_s` | No |
| Stabilisation, which moves the lens centre from shot to shot | `capture.stabilised`, `intrinsics` | No |
| Accuracy of position, heading, gravity | `evidence` | Partly |
| How sure the result is | `quality.covariance`, `other_places` | Partly: one position figure and other places |

Both gaps that this table showed in the engine are closed since 2026-12-31: the operations accept the file's `lens` as it
is and refuse a model they can't represent, and the phone engine has the geoid grid to write `h` and to read phone heights.

A wrong lens doesn't show in the misfit. In a synthetic test, a lens centred 29 px off the middle of a 512 px image, solved as
a plain view angle, fitted to 0.2 px with a heading 3.7° off. So `lens.source` matters: a guessed lens limits what a good
misfit proves.

## Photos taken in the app

The app's own camera is the best source for much of this. It can ask iOS for:

- the lens data and distortion table where the phone delivers them; stored raw in `capture`, and fitted to the lens model
- gravity, heading and position with accuracies, at the moment of the shot
- a sky mask, where the phone makes one; stored as `sky-mask.png` with an entry in `evidence.hints` that names its supplier

Which phones and modes deliver which has to be tried on a phone. All of it is optional.

## Publishing

`evidence.position` and `capture` can say more than the user intends, and so can the photo's own metadata. The published copy
leaves out `capture`, `evidence` and the clip unless the user includes them, and holds a photo with its metadata removed.

## Exports

Each is made from the file and never read back as the truth: a bare GeoPose, COLMAP text files, a STAC item with the
perspective fields, KML PhotoOverlay for Google Earth, drawings as GeoJSON or GPX.

## To decide

1. **Zip or plain folder** inside the app? Proposal: a folder while working, a zip when shared.
2. **Photo required?** Proposal: a file may leave the photo out and give only its hash, for photos whose license forbids copying.
3. **Name of the extension,** `.monoplot` or `.oroplot`.
