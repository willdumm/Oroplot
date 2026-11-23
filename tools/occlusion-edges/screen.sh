#!/usr/bin/env bash
# usage: screen.sh NAME VARIANT CKPT|pretrained   (run inside the capped scope)
# Edge maps for the 40 dev probe cases, then edge agreement and the CP inlier rate
# (perturbed start, detection only). Appends one line to /tank/data/scratch/autocp2/screen.txt.
set -e
NAME=$1 VARIANT=$2 CK=$3
R=/tank/data/scratch/autocp2
IDS=/tank/data/scratch/autocp/learned/dev_ids.txt
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
INF=$($R/pyenv.sh -I $R/scripts/infer_occ.py $VARIANT $CK $IDS $R/maps/$NAME --threads 1 | tail -1)
cd /home/will/Documents/terrapic-autocp2/terrain-core
B=target/release/monoplot-cli
C="--dem /tank/data/scratch/mapterhorn/alps-z12.pmtiles --data /tank/data/scratch/geopose3k/data/geoPose3K_final_publish --terrain-px-from /tank/data/scratch/bench-pose/geopose3k-terrain-px.csv"
export AUTOCP_PHOTO_EDGES=ridge:$R/maps/$NAME
E=$($B autocp-probe $C --suite gp-ground --n 40 --split dev --threads 1 --inner-threads 1 --edges-only --out-dir $R/probe/$NAME 2>&1 | grep "^edges")
$B autocp-probe $C --suite gp-ground --n 40 --split dev --threads 1 --inner-threads 1 --no-refine --photo-only --out-dir $R/probe/$NAME > $R/probe/$NAME.log 2>&1
A=$($R/scripts/agg.sh $R/probe/$NAME/gp-ground-autocp-probe-perturbed.csv | grep "^photo" | grep -o "pts/case [0-9.]* | inl<5px [0-9]*%")
echo "$NAME | $INF | ${E#edges } | $A" | tee -a $R/screen.txt
