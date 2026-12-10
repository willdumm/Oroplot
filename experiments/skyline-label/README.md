# Skyline labelling tool

Hand-traced skylines for the Kodiak test set (3147 frames and the iPhone stills). The detector
benchmark scores against `labels/<id>.json`.

    node experiments/skyline-label/server.mjs        # then open http://127.0.0.1:8765

- `photos.json`: the photos to label (absolute paths) and the detector CSV that pre-fills each
  line before its first save.
- `labels/<id>.json`: `{ id, photo, width, height, rows, done, note, updated }`. `rows` has one
  entry per image column: the row (px, from the top edge) where the highest terrain meets the
  sky, or `null` where the skyline is not visible or not known (wing, strut, cloud, none in frame).

Draw with a left drag; mark "not visible" with Shift/right drag; wheel zooms; `?` shows the keys.
Labels save automatically. Stop the server with Ctrl-C when done.
