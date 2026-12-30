# terrapic app

The mobile app: offline maps, monoplots, photographed maps as layers. Nothing is built for a phone yet.

- `docs/plan.md`: the plan, phases, decisions
- `docs/native-boundary.md`: what is Rust and what is native
- `docs/ui/<screen>.md`: one spec per screen
- `ui/`: the UI as data. `catalog.json` (the components screens may use), `screens/` (layouts, A2UI 1.0),
  `strings/`, `tokens.json`, `actions.json`, `scenarios/` (events and the state they must give)
- `proto/`: clickable web versions

```bash
node app/proto/pair-picker/make-scenarios.mjs --check   # screen logic gives the recorded states
node app/tools/check-ui.mjs                             # every screen is sound in every state
node app/proto/build.mjs                                # writes app/proto/dist/pair-picker/ (static files)
```
After an intended change of behavior, run `make-scenarios.mjs` without `--check` and review the diff.
