#!/bin/bash
# Screen generated entries: run.sh per fork over the screening seeds (ctl runs shared/skipped). Usage: screen.sh <lease> <source> <forks...>
L=$1; S=$2; shift 2
for F in "$@"; do ./run.sh $L $F $S 621 622 623; done; echo SCREENDONE
