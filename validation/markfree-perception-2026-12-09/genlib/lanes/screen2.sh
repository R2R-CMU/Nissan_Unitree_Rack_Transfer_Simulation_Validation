#!/bin/bash
# Per-cell screen at weak cells: screen2.sh <lease> <source> <forks...> (seeds 691-693)
L=$1; S=$2; shift 2
for F in "$@"; do ./run.sh $L $F $S 691 692 693; done; echo SCREENDONE
