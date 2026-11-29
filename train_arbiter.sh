#!/bin/bash
# The arbiter from recorded runs (run_collect.sh): every decision step carries the verdict of the rule it learns from
# (relevance.RelevanceGate on the simulator's walkers and props: would the parking plan meet a walker / a prop in the
# next 3 s), read here from the perceived inputs the arbiter sees while driving.
# usage: [PY311=python] ./train_arbiter.sh OUT_DIR RUN_FOLDER [RUN_FOLDER ...]   (folders holding ep*/ episodes)
OUT=${1:?usage: train_arbiter.sh OUT_DIR RUN_FOLDER [RUN_FOLDER ...]}; shift
PY311=${PY311:-python}
here() { pwd -W 2>/dev/null || pwd; }
ROOT=$(cd "$(dirname "$0")" && here)
mkdir -p "$OUT" && OUT=$(cd "$OUT" && here)
ROOTS=""; for R in "$@"; do ROOTS="$ROOTS $(cd "$R" && here)"; done
$PY311 "$ROOT/training/build_rows.py" arbiter "$OUT/rows.npz" $ROOTS || exit 1
cd "$ROOT/scripts" || exit 1
$PY311 -u structure_flow/bev_arbiter.py train "$OUT" "$OUT/rows.npz" --epochs 14 --blind-ready
