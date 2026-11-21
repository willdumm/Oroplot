# Local patches to full.esm.mjs (the vendored exifr full build)

Two small fixes to the HEIC parser, so EXIF is found in HEIC files written by libheif-based tools:

1. `findExtentInIloc` ignored the iloc `base_offset`, so files with a non-zero base offset (heif-enc, ImageMagick,
   GIMP and other libheif writers) failed with "Malformed EXIF data". The base offset is now added to the extent offset.
2. `canHandle` only accepted files whose compatible brands list `heic`. It now also accepts `heix`, `hevc`, `hevx`,
   `heim`, `heis`, `hevm`, `hevs`.
