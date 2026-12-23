#!/bin/bash
# launch_walk.sh STATE.npz PATH.npz LOWER.npz WITHDRAW.npz OPEN.json BENCH.py CODE_DIR TSTOP [ATT_WEIGHT=10000] [REACT=1] [T_P0=0]
# Stage 1 of one walk through simgate (light lane, the bench file must be under an armhold/bench path): a start check (0.05 s) in this shell first,
# then the run to TSTOP. Run folder: mktemp -d under RUN_BASE (required). Exit codes are logged to exit_codes.txt in the run folder.
# Environment required: TRIM_ROOT (folder with g1_free.xml), BENCH_MODULES (trimstack folder of the release code), SIMGATE, PYTHON_BIN, RUN_BASE.
# BENCH_RUN and BENCH_T0 (walk folder and start time of the state; required in state mode) are read by the bench.
# Stage 1 takes the planned end from BENCH_PLANNED_END (default: TSTOP). TSTOP beyond the end of the insertion sets the failed flag in BENCH_NO_RELEASE runs. Stage 2 is not part of this script yet.
set -u
if [ $# -lt 8 ] || [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
  sed -n 2,4p "$0"; echo "ended: no run (give the eight arguments shown above)"; [ $# -lt 8 ] && exit 2 || exit 0; fi
for v in TRIM_ROOT BENCH_MODULES; do [ -n "${!v:-}" ] || { echo "missing environment variable $v"; exit 2; }; done
STATE=$1; PATHF=$2; LOW=$3; WD=$4; OPEN=$5; BENCH=$6; CODE=$7; TSTOP=$8; ATT=${9:-10000}; REACT=${10:-1}; TP0=${11:-0}
for f in "$STATE" "$PATHF" "$LOW" "$WD" "$OPEN" "$BENCH"; do [ -f "$f" ] || { echo "missing file $f"; exit 2; }; done
[ -d "$CODE" ] || { echo "missing CODE_DIR $CODE"; exit 2; }
SG=${SIMGATE:?set SIMGATE to the simulation gate wrapper}; PY=${PYTHON_BIN:?set PYTHON_BIN to the interpreter}
RUN=$(mktemp -d "${RUN_BASE:?set RUN_BASE to a writable folder}/legs-hold-XXXXXXXX") || { echo "mktemp failed"; exit 2; }
export MUJOCO_GL=egl OMP_NUM_THREADS=2 ARMHOLD_KI=0 BENCH_DET_N=0.2 BENCH_NO_RELEASE=1 BENCH_STATE="$STATE"
LOG=$RUN/exit_codes.txt; echo "run folder $RUN" | tee -a "$LOG"; echo "bench sha256 $(sha256sum "$BENCH" | cut -d" " -f1) planned end ${BENCH_PLANNED_END:-$TSTOP} stop $TSTOP" | tee -a "$LOG"
BENCH_TSTOP=0.05 BENCH_PLANNED_END=0.05 BENCH_START_CHECK=1 "$SG" "$PY" -B "$BENCH" "$CODE" "$PATHF" "$RUN/start_check.npz" "$ATT" "$REACT" "$TP0" "$LOW" "$WD" "$OPEN" > "$RUN/start_check.log" 2>&1
rc=$?; echo "start check exit $rc" | tee -a "$LOG"
if [ $rc -ne 0 ] || ! grep -q "reference check: path row 0 minus state" "$RUN/start_check.log"; then echo "start check FAILED, stage 1 not started" | tee -a "$LOG"; grep -h "REFUSED\|START CHECK" "$RUN/start_check.log" | tee -a "$LOG"; exit 4; fi
BENCH_TSTOP=$TSTOP BENCH_PLANNED_END=${BENCH_PLANNED_END:-$TSTOP} BENCH_START_CHECK=0 "$SG" "$PY" -B "$BENCH" "$CODE" "$PATHF" "$RUN/stage1.npz" "$ATT" "$REACT" "$TP0" "$LOW" "$WD" "$OPEN" > "$RUN/stage1.log" 2>&1
rc=$?; echo "stage 1 exit $rc" | tee -a "$LOG"; grep -h "^  [a-z]\|^TOTAL\|W pose\|REFUSED\|TEST MODE\|exact command" "$RUN/stage1.log" | tee -a "$LOG"
exit $rc
