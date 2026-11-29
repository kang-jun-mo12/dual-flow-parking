#!/bin/bash
# One round of the avoidance Flow's training data (DAgger) on one CARLA 0.9.11 server that is already running.
# Never the benchmark: the odd goal slots (drive.py --slots train; the benchmark's are the even ones), the eight Flow
# cases of scenes.FLOW_CASES with their widened ranges (FLOW_TRAIN_WIDE=1), their own seeds (3 000 000 + 100 000 x ROUND).
#   ROUND 0     the teacher (training/teacher.py) drives every take-over; the Flow only fills the server's slot
#   ROUND k > 0 the Flow STUDENT.pt drives, the teacher labels every decision, drives a fifth of the take-overs and takes
#               over where the student has stood 5 s against its label
# A round drives every cell of the schedule once (OUT/<weather>/schedule.json), the weather turning with the episode
# number (same, mild, large). Every decision is recorded (flow_decisions.npz, steps.npz) for training/build_rows.py.
# usage: CARLA_EGG=path/to/carla-0.9.11-py3.7-*.egg [PY311=python] [PY37=python3.7]
#            ./run_collect.sh OUT_FOLDER ROUND [STUDENT.pt] [CARLA_PORT]
OUT=${1:?usage: run_collect.sh OUT_FOLDER ROUND [STUDENT.pt] [CARLA_PORT]}
ROUND=${2:?ROUND: 0 the teacher drives, 1, 2, ... the student drives}
PY311=${PY311:-python}; PY37=${PY37:-python3.7}
: "${CARLA_EGG:?CARLA_EGG: the carla 0.9.11 egg of Python 3.7}"
here() { pwd -W 2>/dev/null || pwd; }
ROOT=$(cd "$(dirname "$0")" && here)
STUDENT=${3:-$ROOT/weights/avoidance_flow.pt}; PORT=${4:-2000}
mkdir -p "$OUT" && OUT=$(cd "$OUT" && here)
export CARLA_EGG BENCH_DIR="$ROOT/scripts/structure_flow"
export FLOW_TRAIN_WIDE=1 FLOW_COLLECT_CUT=3          # the widened cases; an episode ends 3 s after the hand-back
W="$ROOT/weights"
[ -f "$W/ddp_frontend.pt" ] || { echo "weights/ddp_frontend.pt is missing: download it from the Release (README)"; exit 1; }
if [ "$ROUND" = 0 ]; then DRIVES=1; else DRIVES=0.2; export FLOW_RESCUE=25; fi
SEED=$((3000000+100000*ROUND))
cd "$ROOT/scripts" || exit 1

$PY311 -u structure_flow/system_server.py --port 6510 --refiner "$W/bev_refiner.pt" --flow "$STUDENT" \
  --arbiter "$W/arbiter.pt" --teacher "$ROOT/training" --teacher-drives $DRIVES > "$OUT/system.log" 2>&1 < /dev/null &
SYSTEM=$!
$PY311 -u structure_flow/model_server.py "$W/parking_model.pt" --port 6410 > "$OUT/model.log" 2>&1 < /dev/null &
MODEL=$!
stop() { kill $SYSTEM $MODEL ${SCENES:-} 2>/dev/null; }
trap stop EXIT
ready() {
  until grep -q "$2" "$1" 2>/dev/null; do
    kill -0 "$3" 2>/dev/null || { echo "failed: $1"; tail -5 "$1"; exit 1; }
    sleep 1
  done
}
ready "$OUT/model.log" "model ready" $MODEL
ready "$OUT/system.log" "listening" $SYSTEM
WEATHERS=(same mild large); i=0; SCENES=""
for WT in "${WEATHERS[@]}"; do
  mkdir -p "$OUT/$WT"
  $PY311 -u structure_flow/scene_server.py "$OUT/$WT" --port $((6315+i)) --model-port 6410 > "$OUT/$WT/scene.log" 2>&1 < /dev/null &
  SCENES="$SCENES $!"; ready "$OUT/$WT/scene.log" "listening" $!
  i=$((i+1))
done

drive() {       # drive N WEATHER INDEX [--fresh]
  $PY37 -u structure_flow/drive.py "$OUT/$2" --port "$PORT" --server-port $((6315+$3)) --first "$1" --last $(($1+1)) \
    --count 1 --renderer dx --depth 0 --images 0 --walkers cases --slots train --seed-base $SEED --weather "$2" \
    --flow-port 6510 $4 2>&1 | grep -v "^WARNING" | tee -a "$OUT/$2/client.log" | grep "^ep"
}
n=0
while :; do
  k=$(( (n+ROUND) % 3 )); WT=${WEATHERS[$k]}
  if ! ls -d "$OUT/$WT"/ep$(printf %05d $n)_* > /dev/null 2>&1; then
    drive $n $WT $k
    if tail -1 "$OUT/$WT/client.log" | grep -q "parked spawn failed"; then
      rm -rf "$OUT/$WT"/$(tail -1 "$OUT/$WT/client.log" | cut -d' ' -f1)
      drive $n $WT $k --fresh
    fi
  fi
  n=$((n+1))
  CELLS=$($PY311 -c "import json,sys;print(len(json.load(open(sys.argv[1]))['cells']))" "$OUT/$WT/schedule.json" 2>/dev/null | tr -d '\r')
  [ -n "$CELLS" ] && [ "$n" -ge "$CELLS" ] && break
done
echo "=== round $ROUND: $n episodes in $OUT/{same,mild,large}"
