#!/bin/bash
# On a Mac, after the build: takes a picture of each state, times a live reload and the recorded solves.
#   app/ios/trial.sh <Terrapic.app> <out dir>
set -euo pipefail
app=$1 out=$2 id=dev.dummthings.oroplot here=$(cd "$(dirname "$0")" && pwd); mkdir -p "$out"
xcrun simctl install booted "$app"
shot() { sleep "${2:-2.5}"; xcrun simctl io booted screenshot "$out/$1.png" >/dev/null 2>&1; }
for s in empty one-side four suspect conflict selected; do
  SIMCTL_CHILD_TERRAPIC_SCENARIO=$s xcrun simctl launch --terminate-running-process booted $id >/dev/null; shot "$s"
done
xcrun simctl ui booted appearance dark
SIMCTL_CHILD_TERRAPIC_SCENARIO=good xcrun simctl launch --terminate-running-process booted $id >/dev/null; shot good-dark
xcrun simctl ui booted appearance light

for k in 0.7 0.2; do
  SIMCTL_CHILD_TERRAPIC_SCENARIO=good SIMCTL_CHILD_TERRAPIC_PREVIEW=$k xcrun simctl launch --terminate-running-process booted $id >/dev/null; shot "preview-$k"
done

echo "== offline map"
i=0; for p in -153.2,57.6,10.5 -153.0,57.62,13 -153.0,57.62,14.3,slope -152.74,57.7,12; do
  SIMCTL_CHILD_TERRAPIC_MAP=$p xcrun simctl launch --terminate-running-process booted $id >/dev/null; i=$((i + 1)); shot "map-$i" 8
done

echo "== live reload"
node "$here/../tools/dev-server.mjs" 8940 > "$out/reload.txt" & server=$!
SIMCTL_CHILD_TERRAPIC_SCENARIO=good SIMCTL_CHILD_TERRAPIC_DEV=http://127.0.0.1:8940 xcrun simctl launch --terminate-running-process booted $id >/dev/null; sleep 4
strings="$here/../ui/strings/en.json"; cp "$strings" /tmp/en.json
for i in 1 2 3; do sed -i '' "s/\"primary.add\": .*/\"primary.add\": \"Reloaded $i, pair {n}\",/" "$strings"; sleep 3; done
shot reloaded 1; cp /tmp/en.json "$strings"; kill $server; cat "$out/reload.txt"

echo "== recorded solves"
for f in "$here"/Bench/*.json; do
  [ -e "$f" ] || continue
  SIMCTL_CHILD_TERRAPIC_BENCH=$f xcrun simctl launch --console-pty --terminate-running-process booted $id | grep BENCH | tee -a "$out/bench.txt"
done
