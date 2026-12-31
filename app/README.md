# Oroplot, the terrapic mobile app

App ID `dev.dummthings.oroplot`, future site oroplot.dummthings.dev. The mobile app: offline maps, monoplots, photographed maps as layers. Phase 0: trials, no product yet.

- `docs/plan.md`: the plan, phases, decisions
- `docs/native-boundary.md`: what is Rust and what is native
- `docs/monoplot-format.md`: the monoplot file, a draft
- `docs/ui/<screen>.md`: one spec per screen
- `ui/`: the UI as data. `catalog.json` (the components screens may use), `screens/` (layouts, A2UI 1.0),
  `strings/`, `tokens.json`, `actions.json`, `scenarios/` (events and the state they must give)
- `proto/`: clickable web versions
- `ios/`: the phase 0 trial app; `project.yml` makes the Xcode project, GitHub Actions builds it
- `docs/trials.md`: what the phase 0 trials found

```bash
node app/proto/pair-picker/make-scenarios.mjs --check   # screen logic gives the recorded states
node app/tools/check-ui.mjs                             # every screen is sound in every state
node app/proto/build.mjs                                # writes app/proto/dist/pair-picker/ (static files)
node app/tools/dev-server.mjs                           # sends screen changes to the trial app as you save them
```
After an intended change of behavior, run `make-scenarios.mjs` without `--check` and review the diff.
