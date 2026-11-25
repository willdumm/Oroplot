#!/bin/sh
# usage: stage.sh NAME VARIANT [train_occ.py args...]   (run inside the capped scope)
# One fine-tune, then its screen (edge agreement + probe inliers) on the 40 dev cases.
R=/tank/data/scratch/autocp2
NAME=$1 VARIANT=$2; shift 2
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2
echo "== train $NAME $(date +%T)"
$R/pyenv.sh -I $R/scripts/train_occ.py --variant $VARIANT "$@" --out $R/train/runs/$NAME > $R/logs/train_$NAME.log 2>&1 || exit 1
echo "== screen $NAME $(date +%T)"
grep "^val" $R/logs/train_$NAME.log | tail -3
$R/scripts/screen.sh $NAME $VARIANT $R/train/runs/$NAME/best.pth
echo "== done $(date +%T)"
