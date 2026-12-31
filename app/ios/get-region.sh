#!/bin/sh
# Fetches the trial region's files (made by app/tools/make-region.mjs, kept in the release region-kodiak-1) into app/ios/Region.
set -e
cd "$(dirname "$0")" && rm -rf Region && mkdir Region && cd Region
for f in dem.pmtiles basemap.pmtiles region.json; do curl -fsSL --retry 3 -O "https://github.com/willdumm/Oroplot/releases/download/region-kodiak-1/$f"; done
ls -l
