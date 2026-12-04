#!/bin/bash
# Amendment 4 confirmation: interleave control (gh) and candidate (gq) per seed. Usage: conf.sh <lease> <seed>...
L=$1; shift
for S in "$@"; do ./go.sh $L $S; ./gocand-gq.sh $L $S; done
