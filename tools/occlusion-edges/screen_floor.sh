#!/bin/sh
# Re-screen the maps with a background floor (EDGE_FLOOR=1 in infer_occ.py).
S=/tank/data/scratch/autocp2/scripts/screen.sh
R=/tank/data/scratch/autocp2/train/runs
export EDGE_FLOOR=1
$S tiny_occ_floor tiny $R/tiny_occ/best.pth
$S tiny_occ_matched_floor tiny $R/tiny_occ_matched/best.pth
$S teed_biped_floor teed pretrained
$S pidinet_tiny_bsds_floor tiny pretrained
