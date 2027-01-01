# Settings

**Purpose:** what isn't needed every day. Saved areas first, then the user's own layers, then the rest, all on one page.

- Tapping a saved area opens a sheet: change its shape, detail or layers (opens "Save an area" with it), share it to another phone, rename, delete.
- The user can add layers by address, here or in the layers on the map. They work online only; only layers on the app's own list can be downloaded.
- On mobile data a download waits for Wi-Fi. The list can override it for one download. An interrupted one goes on by itself.
  An update replaces the old files only when complete.
- Before deleting an area, the app says what stops working: photos in the area can't be matched again.

Logic: `app_core::screens::Settings`. Layout: `ui/screens/settings.json`. The states are in `ui/scenarios/settings/`; those with `given` are tested against the logic.

| State of an area | When | Its button |
|---|---|---|
| `ready` | saved | none |
| `loading` | parts are coming | Pause |
| `held` | paused by the user; also after the app was closed | Go on |
| `wifi` | on mobile data, which isn't allowed for it yet | Use mobile data |
| `paused` | no signal | none, it goes on by itself |
| `stopped` | eight parts failed in a row, a part couldn't be written, or the server has a new version of the file | Try again. For a new version the area is planned again and starts from the beginning |
| `failed` | less space than is still to come | Try again |

- An area that is still downloading for the first time can be changed or deleted, not renamed or shared.
- **Sharing** writes the area into one file, `.oroplotarea`, and opens the phone's share sheet. The line below the button says when there isn't room for the file, which
  is as large as the area. It is deleted when the share sheet closes.
- **Receiving:** opening such a file, also one that came by AirDrop, adds the area at once, without a question, and then shows its sheet. A notice stands at the top
  while it's read, and if it can't be taken: no room, a newer Oroplot, damaged. The same area isn't kept twice.
- **Own layers** (`app_core::layers`): one form to add, change and delete, here and under the map's layers. An address is either one of pictures, with z, x and y, `{quadkey}`
  or `{bbox-epsg-3857}` in curly brackets (also `{s}`, `{-y}`, `{zoom}`, `{switch:a,b}`, as other programs write them), or of a PMTiles file with pictures or shapes. A PMTiles file is asked what is in it
  before it is added; for pictures only the address is checked, because no tile is sure to be there. Shapes have no style of their own and are drawn in one color.
  Only https. Without a name the layer is called after its server. They are kept beside the maps, in `.layers`, and so in the phone's backup.
- **Not built yet, and so not shown in the app:** units, permissions, about; "a newer map is available"; how many photos
  depend on an area; the small map beside each area.
