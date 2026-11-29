#!/bin/bash
# The avoidance Flow from the recorded rounds (run_collect.sh): the training rows, then 60 epochs.
#   rows: training/build_rows.py relabels every recorded decision with the teacher's label from the state alone and
#         leaves out every episode of a benchmark slot or scene (ROWS_NO_BENCHMARK=1)
#   training: scripts/structure_flow/bev_flow.py; best.pt is the epoch with the best validation score
# usage: [PY311=python] ./train_flow.sh OUT_DIR ROUND_FOLDER [ROUND_FOLDER ...]
#        e.g. ./train_flow.sh train/flow1 data/round0 data/round1        (each ROUND_FOLDER holds same/ mild/ large/)
# The DAgger loop: round 0 (teacher) -> train -> round 1 with that Flow as the student -> train on rounds 0+1 -> ...
OUT=${1:?usage: train_flow.sh OUT_DIR ROUND_FOLDER [ROUND_FOLDER ...]}; shift
PY311=${PY311:-python}
here() { pwd -W 2>/dev/null || pwd; }
ROOT=$(cd "$(dirname "$0")" && here)
mkdir -p "$OUT" && OUT=$(cd "$OUT" && here)
ROOTS=""
for R in "$@"; do for WT in same mild large; do [ -d "$R/$WT" ] && ROOTS="$ROOTS $(cd "$R/$WT" && here)"; done; done
ROWS_NO_BENCHMARK=1 $PY311 "$ROOT/training/build_rows.py" flow "$OUT/rows.npz" $ROOTS || exit 1
cd "$ROOT/scripts" || exit 1
$PY311 -u structure_flow/bev_flow.py train "$OUT" "$OUT/rows.npz" --epochs 60 --no-previous --blind steer history --perceived 0.6
