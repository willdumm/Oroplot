# Save an area

**Purpose:** get what a trip needs onto the phone, and see what it costs.

- **Rectangle,** north up, with handles on corners and sides; or **Draw it,** any polygon, corner by corner, closed by tapping the first one. A corner can be dragged
  afterwards. The app adds terrain beyond the shape by itself (`plan.md`, section 5), and the size includes it.
- **Detail** is chosen in place: terrain zooms 12, 13 and 14. Standard is chosen beforehand. For the 40 km square shown, standard was measured (58 MB);
  light and fine are scaled from the measured 50 km Rainier square.
- **Layers** says what is downloaded: map and terrain at first, others if chosen, and either of the two can be left out. Without terrain the screen says what won't work.
  Aerial imagery in the gallery stands for a layer to come.
- On mobile data the button changes to waiting for Wi-Fi.

Logic: `app_core::screens::AreaScreen`. Layout: `ui/screens/area.json`. The states are in `ui/scenarios/area/`; those with `given` are tested against the logic.

- **The rectangle stays in the middle of the screen,** 40 km wide at first. Moving the map moves it; after a handle was dragged the map follows, so that all of it shows.
- **Draw it:** a tap sets a corner, a tap on the first one closes the shape. Undo takes back one step: a corner, the closing, or a whole drag.
- The sizes come from the indexes of the online maps, a few seconds the first time, then at once. Without signal there are none, and so nothing can be saved.
- At most 2 GB for one area, and never more than the phone has free.
- **Name:** the town or island on the map nearest to the middle, otherwise "Area 2". It can be changed in Settings.
- Changing a saved area opens the same screen. The old files stay in use until the new ones are complete.

| Gesture | Without it |
|---|---|
| Drag a handle or corner | none yet |
| Tap corners | none yet |

| Role | iOS | Android |
|---|---|---|
| The map with the shape | `AreaCanvas`: MapLibre with the lines drawn over it | MapLibre with a `Canvas` over it |
| Handles | touches within 24 points of one; the map keeps the others | the same in dp |
