#!/bin/sh
# Sequential fine-tunes (run inside the capped scope). Plain run first; the MatchED run
# continues from the plain run's best checkpoint with the head joined (the paper trains
# the base alone for half the schedule, then jointly).
R=/tank/data/scratch/autocp2
T="$R/pyenv.sh -I $R/scripts/train_occ.py"
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2
run() { name=$1; shift; echo "== $name $(date +%T)"; $T "$@" --out $R/train/runs/$name > $R/logs/train_$name.log 2>&1; echo "== $name exit $? $(date +%T)"; grep "^val" $R/logs/train_$name.log | tail -2; }
for v in $VARIANTS; do
  case $v in tiny) it=600; mi=200; bs=4;; small) it=500; mi=150; bs=4;; full) it=400; mi=150; bs=2;; esac
  run ${v}_occ --variant $v --iters $it --bs $bs --crop 256 --lr 5e-4 --val-every 100
  run ${v}_occ_matched --variant $v --matched --init $R/train/runs/${v}_occ/best.pth --iters $mi --bs $bs --crop 256 --lr 2e-4 --val-every 50
  rm -f $R/train/runs/*/last.pth.tmp
done
