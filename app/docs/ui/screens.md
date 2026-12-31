# The screens of phases 2-4

Draft 1, 2026-12-31, for the user's approval. Eleven screens, 70 states. The gallery shows all of them and can be tapped through:
`node app/proto/build.mjs gallery`, then serve `app/proto/dist/gallery/`.

Each screen is `ui/screens/<screen>.json`, each state `ui/scenarios/<screen>/<state>.json`: the title says what the state is, `expect` is what the
screen logic must give, `go` is where each control leads. So this file has no table of states; it holds what those files can't show.
When a screen is built, its section moves to its own file, like [pair-picker.md](pair-picker.md).

## Rules for all of them

1. **Three places:** Map, Pictures, Offline. Everything else opens from one of them and goes back to it. Phase 5 adds Explore.
2. **At most one main button** on a screen, always at the bottom, at the right of its row.
3. **No popups for messages.** What the user should know stands in the screen (`Notice`), with the way out beside it. Only deleting asks first.
4. **Nothing is lost by leaving.** A match in progress, a half-made pair, a frame for an area: all are kept.
5. **Every estimate says how good it is,** in distance: "usually within 130 ft". Never a percentage or a score.
6. **Words:** *match* for finding where a picture belongs, *view* for a landscape photo, *map picture* for a board, scan or PDF, *saved area*
   for an offline region. Not: solve, pose, georeference, monoplot, DEM. The file's name for the user is "Oroplot picture".
7. **Units** follow the phone's setting. Contours are in feet only for now, and the layer list says so.

## Shared parts on each platform

| Part | iOS | Android |
|---|---|---|
| Places at the bottom | `TabView` | `NavigationBar`; `NavigationRail` on wide screens |
| `Panel` (about one chosen thing) | Sheet at a small detent, doesn't dim | `BottomSheetScaffold` |
| `Sheet` | Sheet with detents | `ModalBottomSheet` |
| `Segments` | Segmented `Picker` | `SegmentedButton` |
| `Switch`, `ChoiceRow`, `Row` | `Toggle`, checkmark row, `NavigationLink` | `Switch`, radio row, `ListItem` |
| Search field on the map | `searchable` in its own screen | `SearchBar` |
| `MapView`, `PhotoView`, `CameraView` | UIKit views, MapLibre, AVFoundation | MapLibre, `Canvas`, CameraX |
| Back | Button and edge swipe | System back |

**Wide screens** (phone on its side, tablet): what stands under the map or picture moves to its right side. Bars keep their edge.

**Without gestures:** pan, zoom and turn have arrow keys, + and -, [ and ]. A place tapped on the map or picture can also be reached by search. Lining up by hand has
buttons for each direction. Drawing without a finger isn't solved.

**Read aloud:** map and picture have a label, and their marks are elements with a name and distance. `Prompt` and `Notice` are announced when they change.

## Map

**Purpose:** see where you are, without signal. **Opens** at the start.

- The position button follows; moving the map ends that. While following it is highlighted.
- A track is recorded in the background, and says so in the panel until finished. Its name is suggested from the places at both ends.
- Outside saved areas the map still loads when there is signal, and offers to save the area. Without signal, a line marks where the saved map ends,
  because terrain goes on past it and would look like empty land (trial A).
- Map pictures are layers here too. Their strength slider shows only when one is on.

## Search

**Purpose:** find a place by name or coordinates in the saved areas. Nearest first. **Leaves** to the place on the map.

## Offline maps, Save an area, A saved area

**Purpose:** get what a trip needs onto the phone, and see what it costs.

- The frame stays and the map moves under it. The app adds terrain beyond the frame by itself (`plan.md`, section 5), and the size includes it.
- Three levels of detail, which are terrain zooms 12, 13 and 14. Standard is chosen beforehand. For the 40 km square shown, standard was measured (58 MB);
  light and fine are scaled from the measured 50 km Rainier square.
- On mobile data the button changes to waiting for Wi-Fi. The list can override it for one download.
- An interrupted download goes on by itself. An update replaces the old files only when complete.
- Before deleting, the app says what stops working: photos in the area can't be matched again.

## Pictures

**Purpose:** all pictures, and what each still needs from you. Views and map pictures together, with a filter.

- Under each: what it is once it's done, otherwise what is missing. "Check the match" and "Needs your help" are the two that wait for the user.
- "Take a photo" is the main button. Library, photographing a map, and files are behind Add.
- From the library, the app can't always tell a view from a map. It guesses, and the match screen has to offer the other way (not drawn yet).

## Camera

**Purpose:** take a picture with everything the match needs. **Leaves** to the match, or for a map, to its edges.

- Records position, direction, tilt and lens data with their accuracy (`monoplot-format.md`). Asks for a sky mask where the phone offers one; nothing on the screen depends on it.
- Never refuses to take the picture. Poor position is said, with the remedy.
- The system camera stays usable: photos from the library go the same way, with less data.

## Match

**Purpose:** find where the view was taken from and which way it looks, and let the user judge it.

- Starts by itself as soon as the photo is there. Can be left; the library shows its state.
- **Only the user calls it done.** "It fits" is offered for a doubtful match too, but isn't the main button there.
- The reasons for doubt come from the engine's verdict, a code with numbers; the text is ours.
- "Hide lines" is for comparing. Also: hold the picture to hide them, let go to show them.
- Without terrain on the phone and without signal, the photo waits and is matched when the area is saved. It never fits to a false horizon.

## Improve a match

**Purpose:** give the one hint that helps most. The app names it, the others stand below.

| Situation | Suggested first |
|---|---|
| Skyline found on part of the photo, or jumpy | Fix the skyline |
| No skyline in the photo | Match points |
| Position poor or missing | Move where I stood |
| Several directions fit about equally | Match a ridge |
| Two attempts failed | Line up by hand |

This order is a first guess, to be tested on the test photos before it's built. Points and ridges open the pair picker. "Match again" goes back to Match.

## Look at a picture

**Purpose:** find yourself, your tracks and places in a picture, and draw on it. One viewer for views and map pictures (`plan.md`, section 7).

- **In the picture / On the map** stays on the same place when switched. For a view, "On the map" shows where it was taken and what it sees; laying the photo
  itself over the terrain comes later.
- Position is drawn with its error and that of the match. Behind terrain: a pale dot and a note. Outside: an arrow at the edge with the distance.
- A tap gives the place on the ground there. A line drawn on a view is laid on the terrain, and its length is the length on the ground.
- Double tap fills the height of the screen; a wide photo is small on an upright phone.
- Sharing first says what gives away the position, or for a map picture, that it may be copyrighted.

## Add a map picture

**Purpose:** from a photo, scan or file to a map picture. Edges, then the pair picker, then name and save.

- Edges are found by the phone where it can; the corners can always be dragged.
- A file that knows its position skips matching, but the user still checks it.
- "Usually within" is the leave-one-out error from the pair picker. Tapping it goes back to the pairs.

## Not drawn yet

Settings, permissions at first start, choosing among tracks and saved places in a list, editing a place, typed coordinates for a pair, several maps in one picture,
opening a shared Oroplot picture, a second photo or a Live Photo as help for a match, wide screens. The first four are plain; the others need drawing before they're built.
