# Map

**Purpose:** see where you are, without signal. **Opens** at the start.

- **The selected map's name** stands at the top left; tapping it opens the list of maps. No search field: search is under More, with drawing, sharing,
  renaming, deleting, and everything that is in the map.
- A tapped track or area opens a panel: move it to another map, edit, delete, share it alone.
- The position button follows; moving the map ends that. While following it is highlighted.
- A track is recorded in the background, and says so in the panel until finished. Its name is suggested from the places at both ends, and it goes into the selected map.
- Outside saved areas the map still loads when there is signal, and offers to save the area. Without signal, a line marks where the saved map ends,
  because terrain goes on past it and would look like empty land (trial A).
- Georeferenced maps are layers here too. Their strength slider shows only when one is on. The user's own layers follow, marked "Online only".
- **Layers:** contours, steepness and hill shading. The choice stays over restarts, and so does following.

Logic: `app_core::screens::MapScreen`. Layout: `ui/screens/map.json`. The states are in `ui/scenarios/map/`; those with `given` are tested against the logic.

Only one notice shows, the first of these that applies:

| Notice | When | Its button |
|---|---|---|
| `gps_off` | the user asked for the position, but the app may not know it. Gone when the map is moved | the app's page in the phone's settings |
| `none_saved` | no signal, nothing saved | none |
| `edge` | no signal, and the middle of the map is outside all saved areas | Settings |
| `gps_rough` | the map follows a position that may be off by more than 100 m | none |
| `unsaved` | signal, zoom 11 or closer, and the middle is neither in a saved area nor in one that is downloading | Save an area |

- The phone asks whether the app may know the position when the position button is pressed for the first time, not at the start.
- Zooming with two fingers doesn't end following; pulling the map does.
- Without signal a broken line goes around every saved area, also where two overlap.
- **Not built yet, and so not shown in the app:** named maps with their name and More, recording, places, search, own layers, georeferenced maps.

| Role | iOS | Android |
|---|---|---|
| The map | `MapCanvas` on `GroundMap`: MapLibre, which draws the position, its circle and the direction | MapLibre with its location component |

## Maps and what is in them (sheets)

- Tapping a map in the list shows it. New map and Import stand below the list.
- What is in a map is seen under More, for the map that is shown. To see or change another one, show it first.
- An imported file becomes a new map or goes into the shown one; the user is asked each time.
- A whole map is shared as an Oroplot map (everything, for another phone, also by AirDrop) or as GPX, KML or GeoJSON.
- Before deleting, the app says what goes with it and what stays.
- Search: by name or coordinates, nearest first. Without signal only in the saved areas.
