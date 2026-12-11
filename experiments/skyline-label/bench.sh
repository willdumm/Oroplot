#!/bin/sh
# bench.sh OUTDIR [OVERRIDES] [BIN] : run sky_detect (step 1) on the labelled photos and on f001 + f040 of
# each no-skyline Live Photo (3074-3114), then score against labels/. OVERRIDES as DetectOptions::with_overrides.
here=$(cd "$(dirname "$0")" && pwd)
out=$1; o=${2:--}; bin=${3:-$here/../../terrain-core/target-sky/release/examples/sky_detect}
S=/tank/data/nobackup/scratch/sfm
mkdir -p "$out"
node -e 'for (const p of JSON.parse(require("fs").readFileSync(process.argv[1]))) console.log(p.id, p.photo)' "$here/photos.json" |
while read -r id photo; do "$bin" "$photo" "$o" 1 > "$out/$id.csv" 2>/dev/null; done
for v in 3074 3075 3103 3104 3106 3107 3108 3109 3110 3111 3112 3113 3114; do
  for f in f001 f040; do "$bin" "$S/pose-new/v$v/frames/$f.png" "$o" 1 > "$out/none-$v-$f.csv" 2>/dev/null; done
done
node "$here/score.mjs" "$out"
