#!/bin/sh
# Fetches the recorded solves (elevation tiles and arguments) from the `trial-data` branch into app/ios/Bench.
cd "$(dirname "$0")" && rm -rf Bench && git clone -q --depth 1 --branch trial-data "${1:-https://github.com/willdumm/terrapic.git}" Bench && rm -rf Bench/.git && ls -l Bench
