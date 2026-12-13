#!/bin/bash
# The obstacle benchmark (scripts/structure_flow/bench_scenes.py) on one CARLA 0.9.11 server that is already running:
# the DDP evaluation's 96 episodes (16 goal slots x 6 starts) with one obstacle case each and 32 episodes with several
# pedestrians at once (two cases, one per goal slot), 128 in all, in the DDP evaluator's Same weather.
# usage: CARLA_EGG=path/to/carla-0.9.11-py3.7-*.egg [PY311=python] [PY37=python3.7] [ORACLE=1]
#            ./run_benchmark.sh OUT_FOLDER [CARLA_PORT] [EPISODES.json]
#   EPISODES.json a JSON list of episode numbers (default: all 128 - 0..95, 96..111, 128..143; bench_scenes.ALL)
#   ORACLE=1      the privileged teacher (training/teacher.py, reads the simulator's objects) drives every take-over
#                 instead of the avoidance Flow: the check that every episode can be parked (tools/bench_verify.py)
#   WALKERS=sfmrand  the random-route pedestrian benchmark instead (scripts/structure_flow/sfm_scene.py, ped_sfm.py):
#                 the DDP evaluation's 96 episodes (default list 0..95) with 4-8 social-force pedestrians, no props;
#                 SFM_SCENE_SEED=K picks the scene set K (repetition K: SFM_SCENE_SEED=K SYSTEM_ARGS="--seed K");
#                 START_JITTER=1.5,5,30 moves the car's start (+-1.5 m across, +-5 m along, +-30 deg; start_jitter.py)
#   IMAGES=1      also save the 6 camera images at 10 Hz (camera_*/NNNN.png; TOP_VIEW=1 adds a camera from above, CHASE_VIEW=1 one behind and above the car, CHASE_FRONT=1 keeps it in front looking back)
# Ablations (README, the component comparison):
#   NOFLOW=1                   no avoidance policy: the parking trajectory generator alone (no system server)
#   SYSTEM_ARGS="--evade 0"    the candidate action safety filter's short check only; "--evade -1": no filter
#   FLOW_RISK=rule FLOW_GATE_WALKERS=perceived   the rule's verdict on the perceived people in the risk predictor's place
# Episodes already in OUT_FOLDER are not driven again. The summary: python tools/bench_summary.py OUT_FOLDER
OUT=${1:?usage: run_benchmark.sh OUT_FOLDER [CARLA_PORT] [EPISODES.json]}
PORT=${2:-2000}; CELLS=${3:-}
PY311=${PY311:-python}; PY37=${PY37:-python3.7}
: "${CARLA_EGG:?CARLA_EGG: the carla 0.9.11 egg of Python 3.7}"
here() { pwd -W 2>/dev/null || pwd; }                # a Windows path under Git Bash: the Pythons are native
ROOT=$(cd "$(dirname "$0")" && here)
mkdir -p "$OUT" && OUT=$(cd "$OUT" && here)
export CARLA_EGG BENCH_DIR="$ROOT/scripts/structure_flow"
W="$ROOT/weights"
[ -f "$W/ddp_frontend.pt" ] || { echo "weights/ddp_frontend.pt is missing: download it from the Release (README)"; exit 1; }
if [ -n "$CELLS" ]; then
  LIST=$($PY311 -c "import json,sys;print(' '.join(map(str,json.load(open(sys.argv[1])))))" "$CELLS" | tr -d '\r')
elif [ "$WALKERS" = "sfmrand" ]; then
  LIST=$(seq 0 95 | tr '\n' ' ')
else
  LIST=$(cd "$ROOT/scripts/structure_flow" && $PY311 -c "import bench_scenes;print(' '.join(map(str,bench_scenes.ALL)))" | tr -d '\r')
fi
TEACHER=""; [ "$ORACLE" = "1" ] && TEACHER="--teacher $ROOT/training --teacher-drives 1"
FLOW_PORT=6510; [ "$NOFLOW" = "1" ] && FLOW_PORT=0
cd "$ROOT/scripts" || exit 1

SYSTEM=""
if [ "$FLOW_PORT" != "0" ]; then
  $PY311 -u structure_flow/system_server.py --port 6510 --refiner "$W/bev_refiner.pt" --flow "$W/avoidance_flow.pt" \
    --arbiter "$W/arbiter.pt" $TEACHER ${SYSTEM_ARGS:-} > "$OUT/system.log" 2>&1 < /dev/null &
  SYSTEM=$!
fi
$PY311 -u structure_flow/model_server.py "$W/parking_model.pt" --port 6410 > "$OUT/model.log" 2>&1 < /dev/null &
MODEL=$!
stop() { kill ${SYSTEM:-} $MODEL ${SCENE:-} 2>/dev/null; }
trap stop EXIT
ready() {       # ready LOG WORDS PID: the process says it listens, or it has ended
  until grep -q "$2" "$1" 2>/dev/null; do
    kill -0 "$3" 2>/dev/null || { echo "failed: $1"; tail -5 "$1"; exit 1; }
    sleep 1
  done
}
ready "$OUT/model.log" "model ready" $MODEL
[ -n "$SYSTEM" ] && ready "$OUT/system.log" "listening" $SYSTEM
$PY311 -u structure_flow/scene_server.py "$OUT" --port 6315 --model-port 6410 > "$OUT/scene.log" 2>&1 < /dev/null &
SCENE=$!
ready "$OUT/scene.log" "listening" $SCENE

drive() {       # drive N [--fresh]: one episode
  $PY37 -u structure_flow/drive.py "$OUT" --port "$PORT" --server-port 6315 --first "$1" --last $(($1+1)) --count 1 \
    --renderer dx --depth 0 --images ${IMAGES:-0} --walkers ${WALKERS:-ddpobs} --weather same --flow-port $FLOW_PORT $2 2>&1 \
    | grep -v "^WARNING" | tee -a "$OUT/client.log" | grep "^ep"
}
for n in $LIST; do
  ls -d "$OUT"/ep$(printf %05d $n)_* > /dev/null 2>&1 && continue
  drive $n
  if tail -1 "$OUT/client.log" | grep -q "parked spawn failed"; then     # actors left on the server: the map anew
    rm -rf "$OUT"/$(tail -1 "$OUT/client.log" | cut -d' ' -f1)
    drive $n --fresh
  fi
done
$PY311 "$ROOT/tools/bench_summary.py" "$OUT"
