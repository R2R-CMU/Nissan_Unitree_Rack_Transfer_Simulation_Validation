#!/bin/bash
L=$1; shift; for S in "$@"; do /home/r2r/.local/share/reel-to-real/exam-2026-validation/sim_kitting/fullstack/results/backend/stock-rack-holdout/dec03-push-recovery/go3.sh posture3-gh A $S $L -- --probe -0.2 -0.29 0.23 --seconds 1.5; done
