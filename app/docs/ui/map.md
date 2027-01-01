# Map

**Purpose:** see where you are, without signal. **Opens** at the start.

- **The selected map's name** stands at the top left; tapping it opens the list of maps. No search field: search is under More, with drawing, sharing,
  renaming, deleting, and everything that is in the map.
- A tapped track, place or area opens a panel: move it to another map, rename, delete, share it alone. Opened from the list under More, the map goes there too.
- The position button follows; moving the map ends that. While following it is highlighted.
- A track is recorded in the background, and says so in the panel until finished. Its name is suggested from the places at both ends, and it goes into the selected map.
- Outside saved areas the map still loads when there is signal, and offers to save the area. Without signal, a line marks where the saved map ends,
  because terrain goes on past it and would look like empty land (trial A).
- Georeferenced maps are layers here too. Their strength slider shows only when one is on. The user's own layers follow, marked "Online only".
- **Layers:** contours, steepness, hill shading and the user's own layers ([settings.md](settings.md)). The choice stays over restarts, and so does following.
- Own layers lie over our map and its contours, the last one on top, but under tracks and places. A new one shows at once.

Logic: `app_core::screens::MapScreen`. Layout: `ui/screens/map.json`. The states are in `ui/scenarios/map/`; those with `given` are tested against the logic.

Only one notice shows, the first of these that applies:

| Notice | When | Its button |
|---|---|---|
| `not_kept` | a change to the maps couldn't be written; gone with the next one that can | none |
| `no_track` | a finished track had no line. Gone when the map is moved | none |
| `gps_off` | the user asked for the position, but the app may not know it. Gone when the map is moved | the app's page in the phone's settings |
| `none_saved` | no signal, nothing saved | none |
| `edge` | no signal, and the middle of the map is outside all saved areas | Settings |
| `gps_rough` | the map follows, or a track records, a position that may be off by more than 100 m | none |
| `unsaved` | signal, zoom 11 or closer, and the middle is neither in a saved area nor in one that is downloading | Save an area |

- The phone asks whether the app may know the position when the position button is pressed for the first time, not at the start.
- Zooming with two fingers doesn't end following; pulling the map does.
- Without signal a broken line goes around every saved area, also where two overlap.
- **Not built yet, and so not shown in the app** (`can` in the view, and null values): georeferenced maps.

| Role | iOS | Android |
|---|---|---|
| The map | `MapCanvas` on `GroundMap`: MapLibre, which draws the position, its circle and the direction | MapLibre with its location component |
| What is in the shown map | the `items` layers of the map style, filled from the map's own file (`map.items` in the view) | the same |
| Own layers | raster and vector sources added to the style, from `map.added`; MapLibre asks their servers itself, and reads PMTiles | the same |
| Positions for a track | `Recorder`: Core Location, goes on in the background with permission "while using" | a foreground service |
| Name, file to import, share sheet | `Dialogs` | the system's |

## Recording a track

Logic: `app_core::maps::Recording`, which writes every point to a file at once. After a crash or a restart the recording goes on by itself, after a gap.

- Left out: positions that may be off by more than 50 m, and steps under 5 m or under half the error, so that a rest isn't a walk. The time counts rests, not pauses.
- Without permission for the position nothing starts, and the notice says why.
- The suggested name comes from the user's own places within 200 m of each end, or else from the map's names (400 m, towns 800 m); without any it is "Track" and the day.
- A tapped thing takes the place of the recording's panel until it is closed.

## Drawing

- A line, an area or a point, by touching the map; each corner can be dragged. Undo goes back one step, a whole drag at a time.
- It is saved into the shown map under a name from the places at its ends, or in its middle, if there are any. Closing asks first once there are three points.
- The corners are `Marks`, as on the screen that saves an area.

## Maps and what is in them (sheets)

- Tapping a map in the list shows it, and the map goes to what is in it. New map and Import stand below the list. A new map only asks for its name.
- There is always a map: "My map" from the start, and again after the last one is deleted.
- What is in a map is seen under More, for the map that is shown. To see or change another one, show it first.
- An imported file becomes a new map or goes into the shown one; the user is asked each time. A file opened from another app, or received by AirDrop, asks the same.
- Moving a thing: the other maps are listed, with a switch to leave a copy, and New map.
- A whole map is shared as an Oroplot map (everything, for another phone, also by AirDrop) or as GPX, KML or GeoJSON ([map-format.md](../map-format.md)).
- Before deleting, the app says what goes with it and what stays.
## Places and search

- Touching a name on the map, or holding a finger anywhere, opens the place's panel: how high, how far from the user, and "Save to" the shown map. A saved place is a thing like others.
- Search (`app_core::names`): by the start of any word, nearest first, in the shown map and in the names of the **saved areas**, read from their map tiles; with signal too. Or by coordinates. At first it lists the last five found.
