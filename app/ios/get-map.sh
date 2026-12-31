#!/bin/sh
# Fetches what the map needs and git doesn't hold:
#   Region/     the trial region's files, made by app/tools/make-region.mjs and kept in the release region-kodiak-1
#   Frameworks/ MapLibre, without Xcode's package manager, whose download of it hung on the cloud Mac
set -eu
cd "$(dirname "$0")"
get() { curl -fsSL --retry 3 --connect-timeout 20 --max-time 240 -o "$1" "$2"; }

version=7.2.0 sum=9c46aad2afedfb1fc55f2903508498f045ba45b70f84d2850897ff2b01b995e0
rm -rf Frameworks Region; mkdir Frameworks Region
get Frameworks/m.zip "https://github.com/maplibre/maplibre-native/releases/download/ios-v$version/MapLibre.dynamic.xcframework.zip"
echo "$sum  Frameworks/m.zip" | shasum -a 256 -c -
unzip -q Frameworks/m.zip -d Frameworks && rm Frameworks/m.zip

for f in dem.pmtiles basemap.pmtiles region.json; do get "Region/$f" "https://github.com/willdumm/Oroplot/releases/download/region-kodiak-1/$f"; done
ls -l Region Frameworks
