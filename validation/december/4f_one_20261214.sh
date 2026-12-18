#!/bin/bash
# one 4f dump: args slot tag mode cand
D=/home/r2r/nissan-dev-jyYGkFqE
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 TRIM_ROOT=$D/variants/sensorsD
/home/r2r/nissan-dec-runtime/bin/python -B $D/diag/4f_dump.py $D/fix-D-$1-s0 "$4" "$3" $D/diag/4f_dump_$1_$2.json
