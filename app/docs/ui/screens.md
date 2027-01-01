# The screens of phases 2-4

Draft 3, 2026-12-31. The user approved draft 2 and asked for simpler flows, shorter wording and fewer nested pages; this is that pass. Eight screens
besides the pair picker instead of sixteen, 93 states. The gallery shows all of them and can be tapped through:
`node app/proto/build.mjs gallery`, then serve `app/proto/dist/gallery/`.

Each screen is `ui/screens/<screen>.json`, each state `ui/scenarios/<screen>/<state>.json`: the title says what the state is, `expect` is what the
screen logic must give, `go` is where each control leads. What several screens use is in `ui/parts/` (drawing bar, sharing, asking before deleting, adding a layer);
a screen names its parts, and `tools/screen-file.mjs` puts them together, so the renderers see one plain A2UI file. So this file has no table of states; it holds what those files can't show.
When a screen is built, its section moves to its own file, like [pair-picker.md](pair-picker.md).

## Rules for all of them

1. **Three places:** Map, Pictures, Settings. Everything else opens from one of them and goes back to it. Phase 5 adds Explore.
2. **At most one main button** on a screen, always at the bottom, at the right of its row.
3. **Sheets before pages.** A list, a choice or the details of one thing open over the screen they belong to. Only a task that needs the whole screen is a page:
   camera, match, pair picker, picture, edges, choosing an area. From a place at the bottom, nothing but improving a match is more than two pages deep.
4. **No popups for messages.** What the user should know stands in the screen (`Notice`), with the way out beside it. Only deleting asks first.
5. **One named map at a time.** Tracks, routes, places and areas belong to the selected named map, and only its data shows. Saved areas, oriented photos,
   georeferenced maps and the user's own layers are outside, and show in every map (`plan.md`, section 5b).
6. **Nothing is lost by leaving.** A match in progress, a half-made pair, a frame for an area: all are kept.
7. **Every estimate says how good it is,** in distance: "usually within 130 ft". Never a percentage or a score.
8. **Words:** *map* for the user's named map, *oriented photo* for a photo with its position and direction found, *georeferenced map* for a board, scan or PDF
   placed on the ground, *picture* for either, *match* for finding where a picture belongs, *saved area* for an offline region.
   Not: solve, pose, monoplot, DEM.
9. **Units** follow the phone's setting. Contours are in feet only for now, and the layer list says so.

## Shared parts on each platform

| Part | iOS | Android |
|---|---|---|
| Places at the bottom | `TabView` | `NavigationBar`; `NavigationRail` on wide screens |
| `Panel` (about one chosen thing) | Sheet at a small detent, doesn't dim | `BottomSheetScaffold` |
| `Sheet` | Sheet with detents | `ModalBottomSheet` |
| Close and back (`close`, `back` are events; no button in the JSON) | X in the sheet, chevron or Cancel in the bar | The same in Material style |
| `Segments` | Segmented `Picker` | `SegmentedButton` |
| `Switch`, `ChoiceRow`, `Row` | `Toggle`, checkmark row, `NavigationLink` | `Switch`, radio row, `ListItem` |
| Search | `searchable` in the sheet | `SearchBar` |
| Sharing and receiving | `ShareLink`, own file types | `Intent.ACTION_SEND`, intent filters |
| `MapView`, `PhotoView`, `CameraView` | UIKit views, MapLibre, AVFoundation | MapLibre, `Canvas`, CameraX |
| Back | Button and edge swipe | System back |

**Wide screens** (phone on its side, tablet): what stands under the map or picture moves to its right side. Bars keep their edge.

**Without gestures:** pan, zoom and turn have arrow keys, + and -, [ and ]. A place tapped on the map or picture can also be reached by search. Lining up by hand has
buttons for each direction. Drawing without a finger isn't solved.

**Read aloud:** map and picture have a label, and their marks are elements with a name and distance. `Prompt` and `Notice` are announced when they change.

## Map

**Purpose:** see where you are, without signal. **Opens** at the start.

- **The selected map's name** stands at the top left; tapping it opens the list of maps. No search field: search is under More, with drawing, sharing,
  renaming, deleting, and everything that is in the map.
- A tapped track or area opens a panel: move it to another map, edit, delete, share it alone.
- The position button follows; moving the map ends that. While following it is highlighted.
- A track is recorded in the background, and says so in the panel until finished. Its name is suggested from the places at both ends, and it goes into the selected map.
- Outside saved areas the map still loads when there is signal, and offers to save the area. Without signal, a line marks where the saved map ends,
  because terrain goes on past it and would look like empty land (trial A).
- Georeferenced maps are layers here too. Their strength slider shows only when one is on. The user's own layers follow, marked "Online only".

### Maps and what is in them (sheets)

- Tapping a map in the list shows it. New map and Import stand below the list.
- What is in a map is seen under More, for the map that is shown. To see or change another one, show it first.
- An imported file becomes a new map or goes into the shown one; the user is asked each time.
- A whole map is shared as an Oroplot map (everything, for another phone, also by AirDrop) or as GPX, KML or GeoJSON.
- Before deleting, the app says what goes with it and what stays.
- Search: by name or coordinates, nearest first. Without signal only in the saved areas.

## Settings

**Purpose:** what isn't needed every day. Saved areas first, then the user's own layers, then the rest, all on one page.

- Tapping a saved area opens a sheet: change its shape, detail or layers (opens "Save an area" with it), share it to another phone, rename, delete.
- The user can add layers by address, here or in the layers on the map. They work online only; only layers on the app's own list can be downloaded.
- On mobile data a download waits for Wi-Fi. The list can override it for one download. An interrupted one goes on by itself.
  An update replaces the old files only when complete.
- Before deleting an area, the app says what stops working: photos in the area can't be matched again.

## Save an area

**Purpose:** get what a trip needs onto the phone, and see what it costs.

- **Rectangle,** north up, with handles on corners and sides; or **Draw it,** any polygon, corner by corner, closed by tapping the first one. A corner can be dragged
  afterwards. The app adds terrain beyond the shape by itself (`plan.md`, section 5), and the size includes it.
- **Detail** is chosen in place: terrain zooms 12, 13 and 14. Standard is chosen beforehand. For the 40 km square shown, standard was measured (58 MB);
  light and fine are scaled from the measured 50 km Rainier square.
- **Layers** says what is downloaded: map and terrain at first, others if chosen, and either of the two can be left out. Without terrain the screen says what won't work.
  Aerial imagery in the gallery stands for a layer to come.
- On mobile data the button changes to waiting for Wi-Fi.

## Pictures

**Purpose:** all pictures, and what each still needs from you. Oriented photos and georeferenced maps together, each named as what it is, with a filter.

- Under each: what it is once it's done, otherwise what is missing. "Check the match" and "Needs your help" are the two that wait for the user.
- "Take a photo" is the main button. Library, photographing a map, and files are behind Add.
- From the library, the app can't always tell a landscape from a map. It guesses; a failed match offers "This is a map". The other way round isn't drawn yet.

## Camera

**Purpose:** take a picture with everything the match needs. **Leaves** to the match, or for a map, to its edges.

- Records position, direction, tilt and lens data with their accuracy (`oriented-photo-format.md`). Asks for a sky mask where the phone offers one; nothing on the screen depends on it.
- Never refuses to take the picture. Poor position is said, with the remedy.
- The system camera stays usable: photos from the library go the same way, with less data.

## Match

**Purpose:** find where the view was taken from and which way it looks, let the user judge it, and take a hint when it's wrong. All on one screen.

- Starts by itself as soon as the photo is there. Can be left; the library shows its state.
- **Only the user calls it done.** "It fits" is offered for a doubtful match too, but isn't the main button there.
- A doubtful or failed match shows the ways to help at once. For a good one they come after "Not quite".
- The reasons for doubt come from the engine's verdict, a code with numbers; the text is ours.
- "Hide lines" is for comparing. Also: hold the picture to hide them, let go to show them.
- Without terrain on the phone and without signal, the photo waits and is matched when the area is saved. It never fits to a false horizon.

### Ways to help

The app names the one hint that would help most; the others stand below.

| Situation | Suggested first |
|---|---|
| Skyline found on part of the photo, or jumpy | Fix the skyline |
| No skyline in the photo | Match points |
| Position poor or missing | Move where I stood |
| Several directions fit about equally | Match a ridge |
| Two attempts failed | Line up by hand |

This order is a first guess, to be tested on the test photos before it's built. Points and ridges open the pair picker. "Match again" goes back to Match.

## Look at a picture

**Purpose:** find yourself, your tracks and places in a picture, and draw on it. One viewer for oriented photos and georeferenced maps (`plan.md`, section 7).

- **In the picture / On the map** stays on the same place when switched. For an oriented photo, "On the map" shows where it was taken and shades the
  ground that is visible in it: inside the frame and not hidden by terrain. The shading can be switched off. Laying the photo itself over the terrain comes later.
- Position is drawn with its error and that of the match. Behind terrain: a pale dot and a note. Outside: an arrow at the edge with the distance.
- A tap gives the place on the ground there. A line drawn on a photo is laid on the terrain, its length is the length on the ground, and
  it is stored in the selected named map, not in the photo.
- **Match,** under "What's shown": how good it is. For a georeferenced map it leads to the pairs. For an oriented photo it lists the versions
  (`oriented-photo-format.md`), with the ridgelines of the chosen one over the photo, and "Improve it". It also opens after a copy with versions this phone didn't have.
  Someone else's version is added, never put in place of the user's own choice.
- Double tap fills the height of the screen; a wide photo is small on an upright phone.
- Sharing first says what gives away the position, or for a georeferenced map, that it may be copyrighted.

## Georeference a map

**Purpose:** from a photo, scan or file to a georeferenced map. Edges, then the pair picker, then name and save.

- Edges are found by the phone where it can; the corners can always be dragged.
- A file that knows its position skips matching, but the user still checks it.
- "Usually within" is the leave-one-out error from the pair picker. Tapping it goes back to the pairs.

## Not drawn yet

Units and About, permissions at first start, editing a place, track or area, choosing the map to move something to, typed coordinates for a pair, several maps in one picture,
opening a received file other than a track, the details of an own layer, a second photo or a Live Photo as help for a match, wide screens. The first few are plain; the others need drawing before they're built.
