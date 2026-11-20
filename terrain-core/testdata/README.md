# Test data

## synthetic-range.pmtiles

A small synthetic DEM (no real elevation data) for exercising the terrain and
monoplotting code without downloading anything.

- Terrain: `terrain::synthetic::peaks_fn(500.0, test_range(7.65, 45.97))`, a 500 m base
  plus nine Gaussian peaks (up to ~3.1 km) spread over roughly +-16 km around the centre.
- Tiles: 512 px Terrarium-encoded lossless WebP, zoom 8 to 11, covering a 30 km radius around
  lon 7.65, lat 45.97 (about 3.3 MB). Elevations are rounded to 0.25 m before encoding to keep
  the archive small.
- The range only exists inside the archive: terrain queries outside the 30 km square return no data.

The archive is not committed: the `monoplot-cli` end-to-end test generates it on first use
(about 10 s) and later runs reuse it. To generate it by hand:

```sh
cargo run --release -p monoplot-cli -- synth \
  --lon 7.65 --lat 45.97 --radius-km 30 --min-zoom 8 --max-zoom 11 --quantize-m 0.25 \
  --out testdata/synthetic-range.pmtiles
```

Try it:

```sh
cargo run --release -p monoplot-cli -- elevation --dem testdata/synthetic-range.pmtiles 7.65 45.97
cargo run --release -p monoplot-cli -- panorama --dem testdata/synthetic-range.pmtiles \
  --lon 7.65 --lat 45.97 --out pano.png --csv skyline.csv
```
