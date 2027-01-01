# The Oroplot map file

How a named map is kept on the phone, and how it goes to another one. Code: `app_core::maps`.

**A GeoJSON FeatureCollection (RFC 7946) in UTF-8**, ending in `.oroplotmap` when it's shared. So any GIS program can read it, if need be after
changing the ending to `.geojson`. Version 1 adds:

| Where | What |
|---|---|
| collection: `oroplot` | The version, 1. A higher one is refused |
| collection: `name` | The map's name |
| feature: `id` | Text, unique in the map. An import gives new ones |
| `name`, `description` | Of the thing |
| `kind` | `track` (a line with times), `route` (without), `place`, `area`. For readers only: Oroplot goes by the shape and the times |
| `stroke`, `marker-color`, `fill` | `#rrggbb`, as in simplestyle; left out for the app's own color |
| `coordTimes` | Times of a line's points, nested like its `coordinates` |
| `time` | Of a place |

Coordinates are longitude, latitude and, if known, height in metres. Times are `2026-07-04T18:03:22Z`.

Pictures aren't part of a named map. Should a map ever need to bring files along, it becomes a zip with this file in it, as the
[oriented photo](oriented-photo-format.md) is one; a reader can tell by the first two bytes.

## Import and export

| | In | Out | Lost on the way out |
|---|---|---|---|
| Oroplot map, GeoJSON | yes | yes | nothing |
| KML | yes, also KMZ | yes | nothing; times are written as Google's `gx:Track`, which not every program reads |
| GPX | 1.0, 1.1 | 1.1 | colors. An area becomes a closed track of the type `area` |

- The content decides what a file is, not its ending.
- Lines go out as GPX tracks, also drawn ones: more programs take them than routes.
- Left out on the way in: shapes without valid degrees (such as files in metres), lines with one point, links to other files, icons.
- Things without a name get the file's.
- The limit is 64 MB.
