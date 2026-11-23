#!/bin/sh
# usage: capped.sh LOG CMD...   run detached in a memory-capped user scope (4 GB, 2 CPUs, nice 19)
LOG=$1; shift
avail=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)
if [ "$avail" -lt 5 ]; then echo "only ${avail} GB available, not starting"; exit 1; fi
setsid -f systemd-run --user --scope -p MemoryMax=4G -p MemorySwapMax=1G -p CPUQuota=200% nice -n 19 sh -c "$* > $LOG 2>&1; echo exit \$? >> $LOG"
