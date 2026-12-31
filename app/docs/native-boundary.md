# What is Rust, what is native

Draft 1, 2026-12-29.

## The rule

- **Rust decides and remembers.** Anything that must give the same answer on iOS, Android and web, or
  that we want to test on Linux: solving, fitting, terrain, file formats, storage, screen logic.
- **Native senses and draws.** Anything the operating system owns or that runs every frame:
  camera, sensors, gestures, map view, photo decoding, background transfer, and Apple's or Google's
  image recognition.
- **JSON describes the plain parts of a screen** (bars, buttons, lists, sheets), see `ui/`.

Native image recognition is a *supplier of hints*. It never decides a result; it hands Rust a plain
value with a confidence, and Rust weighs it like any other evidence.

## Who does what

| Area | Rust | Native |
|---|---|---|
| Solving, fitting, projecting | All of it | - |
| Screen logic | Screens with real rules: pair picker, oriented photos, named maps, regions, publish | Settings and simple lists |
| Screen layout | - | Drawn from the JSON, except the picture and map views |
| Pan, zoom, crosshair, loupe | - | All of it; tells Rust when a gesture ends |
| Map | Makes contour, slope and overlay tiles | MapLibre view |
| Camera capture | Defines the record it needs | AVFoundation, Core Motion, Core Location |
| Photo decoding (HEIC, Live Photo) | Takes grey or RGBA pixels | ImageIO, PhotoKit, AVFoundation |
| PDF | Reads GeoPDF positions | Renders the page (PDFKit, `PdfRenderer`) |
| Downloads and uploads | What to fetch, checks, resume state, outbox | The transfer itself, so it continues in the background |
| Storage | SQLite schema and files | Gives Rust a folder |
| Tracks | Stores and simplifies | Delivers positions in the background |
| Accounts | Request signing | Sign-in sheet, Keychain |

I expect the native part to be mostly the picture view, the map view and capture. Those have to be
written again for Android whatever we choose.

## Apple's image features worth using

| Feature | API (first iOS) | Gives Rust | Android | Without it |
|---|---|---|---|---|
| Sky mask stored in the photo | ImageIO sky matte (14.1) | A mask; `skyline_from_mask` already takes one | none known | Our detector |
| Tap to fix the sky | `GenerateIterativeSegmentationRequest` (27) | The same mask, from a few taps | none known | Redraw stroke |
| Straighten a board or page | `DetectDocumentSegmentationRequest` (18), document camera (13) | Four corners | ML Kit scanner | Drag the corners |
| Read names on a board | `RecognizeTextRequest` (18) | Text with boxes | ML Kit text | Pick by hand |
| Hide people and foreground | Foreground and person masks (18) | A mask of columns to ignore | ML Kit, in part | Erase tool |
| Line up two frames | Optical flow, homography tracking (18) | Matches | none built in | `sfm-core` |
| Metric camera path while moving | ARKit world tracking (11) | Poses with scale, gravity | ARCore | Clip solve with a speed range |

The Android column is from memory and needs checking.

**Three stand out:**

1. **Names on boards.** Match the text on the board to place names in the downloaded region, and
   suggest pairs. Two or three good names would give a rough fit without any picking, and the
   user corrects from there. A label sits beside its feature, so a suggestion gets a wide error and
   is never accepted by itself.
2. **The sky mask.** Checked 2026-12-30: none of our iPhone 13 Pro photos stores one (`trials.md`, E). Do not
   plan on it. The app's own camera may get one by asking for it when taking the picture, on phones that support
   it (the user's plan, 2026-12-31; to be tried). Making one from a few taps (iOS 27) is still open.
3. **ARKit during capture.** Walking a few metres while framing gives a scaled baseline. That is the piece
   the Live Photo solve lacks today. It helps for nearby ground, not for ridges kilometres away.

## The interface

```rust
/// Implemented in Swift and Kotlin; every method may answer "not available".
#[uniffi::export(with_foreign)]
#[async_trait::async_trait]
pub trait ImageHints: Send + Sync {
    async fn sky_mask(&self, photo: PhotoRef) -> Option<Mask>;      // 8-bit, any size
    async fn page_corners(&self, photo: PhotoRef) -> Option<Quad>;  // photo pixels
    async fn text(&self, photo: PhotoRef) -> Vec<TextBox>;          // text, quad, confidence
    async fn foreground(&self, photo: PhotoRef) -> Option<Mask>;
}
```

Rules that keep this from spreading:

1. **No Apple type crosses.** Only masks, points, text and numbers, in photo pixels, upright.
2. **Every hint is optional.** Each feature works without it, and the web app and the tests run that way.
3. **Hints are saved** with the photo: supplier, OS version, value. A solve can then be repeated
   anywhere, and Apple changing its model doesn't silently change an old result.
4. **Recorded hints are test data.** Capture them once on a phone, replay them on Linux.
5. **A hint must earn its place** by measured gain on our test photos before it's on by default.

Large pixel buffers cross once, as bytes or a file path, and results come back small.

## Still to settle

- Whether `async` calls from Rust into Swift behave well under cancellation. Try it in spike B.
- `GenerateIterativeSegmentationRequest` may need to download its model first, so it can't be
  assumed to work offline.

Sources, checked 2026-12-29:
[Vision](https://developer.apple.com/documentation/vision),
[sky matte](https://developer.apple.com/documentation/imageio/kcgimageauxiliarydatatypesemanticsegmentationskymatte),
[iterative segmentation](https://developer.apple.com/documentation/vision/generateiterativesegmentationrequest),
[document camera](https://developer.apple.com/documentation/visionkit/vndocumentcameraviewcontroller).
