#!/bin/bash
# Hold tests of the six H6B walks (1 s each, light lane through launch_walk.sh) and planted faults. Each case has an expected exit code:
#   0 PASS, 1 NOT PASSED (stage 1), 3 NOT COMPLETE, 4 start check failed or refused. Any mismatch is reported and the script exits 1.
# Required environment: TRIM_ROOT, BENCH_MODULES, SIMGATE, PYTHON_BIN, RUN_BASE, STATE_DIR (h6b_sNN.npz), LOG_DIR (H6B logs h6b_sNN.log),
#   RUNNER (H6B runner script with lines "run sNN <run folder> <gate> <start>"), HOLDS_DIR (output of make_holds.py), BENCH (bench14.py),
#   CODE_DIR (release code of the armhold law), LOWER, WITHDRAW (release npz files), OPEN (open posture json), WORK (output folder for logs).
# T0 is read from each walk's H6B log ("MOVE over 0.5 s (from -> to": to = start of the walk) and checked against the runner's start time.
set -u
for v in TRIM_ROOT BENCH_MODULES SIMGATE PYTHON_BIN RUN_BASE STATE_DIR LOG_DIR RUNNER HOLDS_DIR BENCH CODE_DIR LOWER WITHDRAW OPEN WORK; do [ -n "${!v:-}" ] || { echo "missing $v"; exit 2; }; done
H=$(cd "$(dirname "$0")" && pwd); mkdir -p "$WORK"; export BENCH_STATE_BUS=1
L=$LOWER; W=$WITHDRAW; OP=$OPEN; S21=$STATE_DIR/h6b_s21.npz; BAD=0
expect() { if [ "$2" = "$3" ]; then echo "  ok   $1: exit $3"; else echo "  FAIL $1: exit $3 (expected $2)"; BAD=$((BAD+1)); fi; }
RUN21=$(awk '$1=="run" && $2=="s21" {print $3}' "$RUNNER"); T021=$(grep -o "MOVE over 0.5 s ([0-9.]* -> [0-9.]*" "$LOG_DIR/h6b_s21.log" | awk '{print $NF}')
[ -n "$RUN21" ] && [ -n "$T021" ] || { echo "walk s21: run or T0 missing"; exit 2; }
T0_WRONG=$(awk -v a="$T021" 'BEGIN{printf "%.3f", a+0.1}')
run_case() { # name expected command...
  local name=$1 exp=$2; shift 2; "$@" > "$WORK/$(echo "$name" | tr ' +.,' '____').log" 2>&1; expect "$name" "$exp" $?; }
export BENCH_RUN=$RUN21 BENCH_T0=$T021
run_case "W shifted 5 mm" 4 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21_badW.npz $L $W $OP $BENCH $CODE_DIR 1.0
run_case "posture shifted 5 mrad" 4 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21_badposture.npz $L $W $OP $BENCH $CODE_DIR 1.0
BENCH_T0=$T0_WRONG run_case "T0 +0.1 s" 4 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21.npz $L $W $OP $BENCH $CODE_DIR 1.0
BENCH_STATE_BUS= BENCH_STATE_ZERO_OFFSETS=1 run_case "zero offsets (test mode)" 4 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21.npz $L $W $OP $BENCH $CODE_DIR 1.0
BENCH_PLANNED_END=1.0 run_case "cut at 0.5 s of 1.0 s" 3 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21.npz $L $W $OP $BENCH $CODE_DIR 0.5
BENCH_FORCE_ALARM_AT=0.5 run_case "forced guard alarm" 1 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21.npz $L $W $OP $BENCH $CODE_DIR 1.0
run_case "hold with 4x4 W" 0 "$H/launch_walk.sh" $S21 $HOLDS_DIR/hold_s21_W44.npz $L $W $OP $BENCH $CODE_DIR 1.0
for s in 21 22 23 24 25 26; do
  RUNF=$(awk -v w=s$s '$1=="run" && $2==w {print $3}' "$RUNNER")
  TYPED=$(awk -v w=s$s '$1=="run" && $2==w {print $5}' "$RUNNER")
  T0=$(grep -o "MOVE over 0.5 s ([0-9.]* -> [0-9.]*" "$LOG_DIR/h6b_s$s.log" | awk '{print $NF}')
  if [ -z "$RUNF" ] || [ -z "$T0" ]; then echo "  FAIL walk s$s: run or T0 missing"; BAD=$((BAD+1)); continue; fi
  if [ "$(awk -v a="$T0" -v b="$TYPED" 'BEGIN{print (a-b<1e-6 && b-a<1e-6)}')" != "1" ]; then echo "  FAIL walk s$s: T0 in log and runner differ"; BAD=$((BAD+1)); continue; fi
  BENCH_RUN=$RUNF BENCH_T0=$T0 run_case "walk s$s hold" 0 "$H/launch_walk.sh" "$STATE_DIR/h6b_s$s.npz" "$HOLDS_DIR/hold_s$s.npz" $L $W $OP $BENCH $CODE_DIR 1.0
done
echo "mismatches: $BAD"; echo done > "$WORK/done.txt"; [ "$BAD" = "0" ]
