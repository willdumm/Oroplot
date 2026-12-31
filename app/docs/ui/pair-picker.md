# Pair picker

Draft 2, 2026-12-29. Prototype: `proto/pair-picker`. Layout: `ui/screens/pair-picker.json`.
States: `ui/scenarios/pair-picker/`. Logic: `proto/pair-picker/core.js`, to be ported to Rust.

**Purpose:** match spots in a picture to spots on the ground until the picture can be placed.
Used for georeferenced maps first, then control points and ridge matches of oriented photos.

**Arrives from** "Import and crop" (overlay) or "Improve" (oriented photo). **Leaves** by Done, to the fit review
or the solved photo, or Cancel, which keeps a draft.

## How it works

1. Two views: the photo and the map. Each has a fixed crosshair, and the picture moves under it.
2. Pick in either of two ways, at any time, with no switch:
   - **Crosshair:** put the same spot under both, tap **Add pair**. One tap makes the pair.
   - **Press and hold** (350 ms, finger still): a lens opens above the finger; slide to the spot, let go. That sets
     one side. Set the other by holding there, or with its crosshair and **Add pair**. Undo drops a half-made pair.
     With a pair selected, holding corrects that side of it.
3. From two pairs on, the other view **follows** the one you move, including turn and zoom. If you then
   move the second view, that is a correction, and the first stays where it is.
4. Each pair shows how far the *other* pairs put it from where you did (leave-one-out).
5. When one pair is clearly wrong and there are enough pairs to tell, the app names it.
   When one merely fits worse than chance would explain, a plain-colored hint suggests a second look.
   Tapping the pair ends the hint, unless the pair is then moved and still stands out.

Decided against: enlarging the active view, as the first plan said. It moves the target just as
you aim. The divider can be dragged instead.

## First phone test, 2026-12-29

One person, 390x743 at 3x, press and hold first. They like both, so both stay.

| Way | Pairs | Median miss | Median time |
|---|---|---|---|
| Press and hold | 5 | 1.5 px, 3 m | 25 s |
| Crosshair | 4 | 2.3 px, 5 m | 26 s |

Too few pairs to rank them. The first pair was 67 m off, and the app showed 48 m when the whole board was 15 m off.
Simulating those misses at random places (2,000 runs, seed 2052325309), the shown error's median was 38 m against
a true 25 m, and the bad pair was named in only 21% of runs: 67 m is not far enough beyond the drawing's own 20 m or so.
Hence the hint. It is an outlier test that allows for where each pair sits, set to speak by chance on about 1 board in 20.
Simulated, 500 boards each, pairs spread out, seed 924891068:

| Pairs | 67 m miss named: hint (red warning) | Hint on a board with no miss |
|---|---|---|
| 6 | 0% (8%) | 0% |
| 7 | 33% (23%) | 0% |
| 9 | 85% (36%) | 3% |
| 12 | 96% (10%) | 3% |

With pairs placed at random instead, needless hints rise to 9% at nine pairs and 14% at twelve, where the drawing itself bends.

**To check on a phone:** does the lens ever open during a slow drag? Is 350 ms too long a wait?

## States

| State | Prompt | Main button | Scenario |
|---|---|---|---|
| Nothing yet | Put the same spot under both crosshairs | Add pair 1 | `empty` |
| One side held | Now that spot on the map | Add pair 1 | `one-side` |
| Half-made pair undone | as before the hold | Add pair | `side-undone` |
| 1 pair | A second spot, far from the first | Add pair 2 | `one` |
| 2 pairs, map follows | Correct it, add a third | Add pair 3 | `two` |
| 3 or 4, usable, unchecked | Nothing checks it yet | Add pair | `three`, `four`, `cannot-tell` |
| Bunched | Add one near an empty corner | Add pair | `bunched` |
| Good | Preview it, or Done | Add pair | `good` |
| One disagrees | Pair 5 disagrees. Tap it | Add pair | `conflict` |
| One fits worse | Usable. Pair 3 fits less well: worth a second look | Add pair | `suspect`, `suspect-seen` |
| Pair selected | Move both, or hold one side, to correct it | Move pair 2 here | `selected`, `side-fixed` |
| Pair ignored | as for the rest | Add pair | `ignored` |
| Preview | - | Back | - |

Done and Preview need three pairs. Done is never blocked for a poor fit, but the overlay
carries its error onto the map.

**Known limit:** with four pairs, a wrong one can't be seen: perspective fits any four points.
Hence "nothing checks it yet".

## Fit

| Pairs | Automatic choice |
|---|---|
| 2 | Turn and scale |
| 3 | Stretch |
| 4 | Stretch; perspective if stretch misses by over 3% of the spread |
| 5 or more | Perspective if it predicts left-out pairs at least 10% better, else stretch |

Flexible (thin-plate spline) is only suggested, from eight pairs, when it predicts left-out pairs
much better (under 0.6 of the error). These limits are first guesses, to tune on real boards.

For oriented photos the fit is the engine's camera solve, and "follow" uses `project` and `unproject`.
Everything else is the same. Not in the prototype yet.

## Gestures, and doing without them

| Action | Touch | Keyboard or switch |
|---|---|---|
| Move | Drag; tap to bring a spot to the crosshair | Arrows, Shift for larger steps |
| Pick one side | Press and hold, slide, let go | Crosshair only |
| Zoom | Pinch, double tap | + and - |
| Turn | Two fingers | [ and ] |
| Select a pair | Tap its pin or its chip | Chip |
| Resize the views | Drag the divider | Arrows on the divider |

## Regions and platform elements

| Region | iOS | Android |
|---|---|---|
| Title, Cancel, Done | Navigation bar | Top app bar |
| Two views | Custom, UIKit gesture recognizers | Custom, `pointerInput` |
| Pair chips | Horizontal `ScrollView` | `LazyRow` |
| Main button, Undo, Preview | Bottom bar | Bottom bar |
| Fit choice | Sheet with detents | `ModalBottomSheet` |

Views are stacked in portrait and side by side in landscape. Back or swipe-back with pairs keeps a draft.

## Accessibility

The prompt is announced when it changes. State never depends on color alone: a selected pair changes the
button, a flagged one is named in the prompt, an ignored one is struck through. Targets are at least 44 pt.
Precise picking without sight isn't solved; typed coordinates are the fallback.

## Not in the prototype

Typed coordinates or grid crossings, waypoints as the ground side, saving a draft, landscape-photo
matching, suggestions from text on the board (`native-boundary.md`).
