#!/bin/bash
# run.sh <lease> <seeds...>: every pair, both arms, interleaved
P=$(dirname $0); L=$1; shift
for S in "$@"; do for K in 1 13 10 7; do for C in posture3-gh flarev-gn; do $P/go.sh $C $S $K $L; done; done; done
