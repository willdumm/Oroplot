# Oroplot, the terrapic mobile app

App ID `dev.dummthings.oroplot`, future site oroplot.dummthings.dev. The mobile app: offline maps, oriented photos, georeferenced maps. Now in phase 2, the offline map. The app has its three places: the map with position, layers and named maps, the trials in place of the pictures, and Settings with saved areas.

- `docs/plan.md`: the plan, phases, decisions
- `docs/native-boundary.md`: what is Rust and what is native
- `docs/oriented-photo-format.md`: the oriented photo file, built in the engine
- `docs/map-format.md`: the file of a named map, and import and export
- `docs/ui/screens.md`: the spec of the phase 2-4 screens, approved; `docs/ui/<screen>.md`: one spec per built screen
- Screen logic is in `terrain-core/crates/app-core/src/screens/`, tested against `ui/scenarios/`; `ios/Sources/Surface.swift` joins it to the layouts
- `ui/`: the UI as data. `catalog.json` (the components screens may use), `screens/` (layouts, A2UI 1.0), `parts/` (what several screens share),
  `strings/`, `tokens.json`, `actions.json`, `scenarios/` (events and the state they must give),
  `gallery.json` (what the gallery shows)
- `map/`: the map style, its fonts and icons, and `layers.json`, the layers that may be downloaded
- `proto/`: clickable web versions: `pair-picker`, and `gallery` with every other screen and state
- `ios/`: the app; `project.yml` makes the Xcode project, GitHub Actions builds it
- `docs/trials.md`: what the phase 0 trials found

```bash
node app/proto/pair-picker/make-scenarios.mjs --check   # screen logic gives the recorded states
node app/tools/check-ui.mjs                             # every screen is sound in every state
node app/proto/build.mjs                                # writes app/proto/dist/pair-picker/ (static files)
node app/proto/build.mjs gallery                        # writes app/proto/dist/gallery/, with the pair picker inside
cargo run --release -p app-core --example save_area     # in terrain-core/: saves an area on a computer, as the app will
node app/tools/dev-server.mjs                           # sends screen changes to the trial app as you save them
```
After an intended change of behavior, run `make-scenarios.mjs` without `--check` and review the diff.
