#!/bin/sh
S=/tank/data/scratch/autocp2/scripts/screen.sh
$S pidinet_tiny_bsds tiny pretrained
$S pidinet_small_bsds small pretrained
$S pidinet_full_bsds full pretrained
$S teed_biped teed pretrained
$S segformer_b0 segformer pretrained
$S dav2s_abs dav2abs pretrained
