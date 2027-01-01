#!/bin/sh
# Fetches what the map needs and git doesn't hold:
#   Region/     the trial region's files, kept in the release region-kodiak-1
#   Screens/    the layouts of ui/screens with their shared parts
#   Frameworks/ MapLibre, without Xcode's package manager, whose download of it hung on the cloud Mac
set -eu
cd "$(dirname "$0")"
get() { curl -fsSL --retry 3 --connect-timeout 20 --max-time 240 -o "$1" "$2"; }

version=7.2.0 sum=9c46aad2afedfb1fc55f2903508498f045ba45b70f84d2850897ff2b01b995e0
rm -rf Frameworks Region; mkdir Frameworks Region
get Frameworks/m.zip "https://github.com/maplibre/maplibre-native/releases/download/ios-v$version/MapLibre.dynamic.xcframework.zip"
echo "$sum  Frameworks/m.zip" | shasum -a 256 -c -
unzip -q Frameworks/m.zip -d Frameworks && rm Frameworks/m.zip

for f in dem.pmtiles basemap.pmtiles; do get "Region/$f" "https://github.com/willdumm/Oroplot/releases/download/region-kodiak-1/$f"; done
cat > Region/area.json <<'END'
{"version": 1, "id": "trial-kodiak", "name": "Kodiak (trial)", "level": "fine", "saved": "2026-12-30",
 "shape": {"rect": true, "corners": [[-153.6196, 57.3752], [-152.7804, 57.3752], [-152.7804, 57.8248], [-153.6196, 57.8248]]},
 "layers": [{"id": "map", "file": "basemap.pmtiles", "bytes": 1676936, "attribution": "Protomaps © OpenStreetMap"},
  {"id": "terrain", "file": "dem.pmtiles", "bytes": 67229336, "attribution": "Mapterhorn"}]}
END
node ../tools/screen-file.mjs Screens
ls -l Region Frameworks
