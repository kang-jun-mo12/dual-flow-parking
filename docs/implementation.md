# 구현과 실행

[← README](../README.ko.md)

## 모듈과 파일

파일 경로는 `scripts/` 기준입니다.

| 모듈 | 구분 | 파일 | 가중치 | 파라미터 수 |
|---|---|---|---|---|
| BEV 시맨틱 분할기 | 사전 학습, 고정 | `ddp_frontend/` | `weights/ddp_frontend.pt` (Release) | 108,319,459 |
| 객체 검출기 | 사전 학습, 고정 | `open_frontend/models.py` | `weights/yolov8s-worldv2-carla.pt` | 12,759,880 |
| 깊이 추정기 | 사전 학습, 고정 | `open_frontend/depth_models.py`, `third_party/UniDepth/` | 첫 실행 때 자동으로 받음 | 34,184,323 |
| BEV 투영기 | 계산 | `structure_flow/bev_evidence.py`, `open_frontend/frontend.py`, `geometry.py`, `tracker.py` | | |
| BEV 점유·움직임 추정 네트워크 | 학습 | `structure_flow/bev_refiner.py` | `weights/bev_refiner.pt` | 3,363,108 |
| 보행자 추적기 | 계산 | `structure_flow/bev_perceived.py` (`People`) | | |
| 주차 차량 점유 지도 | 계산 | `structure_flow/perceived_map.py` | | |
| 통합 BEV 장면 표현 | 계산 | `structure_flow/bev_perceived.py`, `bev_truth.py` (격자 정의) | | |
| 주차 궤적 생성기 | 학습, 고정 | `structure_flow/model.py`, `config.py`, `labels.py`, `model_server.py`, `plan_server.py`, `sync_flow/`, `k4_flow_solver/` | `weights/parking_model.pt` | 2,758,857 |
| 충돌 없는 궤적 선택기 | 계산 | `structure_flow/scene_server.py` (`flow_plan`, `model_choice`) | | |
| 경로 충돌 위험 예측기 | 학습 | `structure_flow/bev_arbiter.py`, `bev_arbiter_data.py` | `weights/arbiter.pt` | 756,019 |
| 회피 동작 생성기 | 학습 | `structure_flow/bev_flow.py`, `bev_flow_data.py`, `bev_flow_runtime.py` | `weights/avoidance_flow.pt` | 2,559,434 |
| 주행 모드 전환기 | 규칙 | `structure_flow/supervisor.py` (`FlowDriver`), `relevance.py` (궤적을 따른 차의 위치 예측) | | |
| 후보 동작 안전 필터 | 계산 | `structure_flow/evasion.py`, `safety.py` (차량 운동 모델) | | |
| 경로 추종 제어기 | 계산 | `structure_flow/drive.py` (CARLA 주행 루프), `benchmark.py` (`Tracker`) | | |

시스템 전체 파라미터는 약 1억 6,470만 개이고, 그중 이 저장소에서 학습한 것은 9,437,418개입니다. 실행은 네 개의 프로세스로 나뉩니다.

| 프로세스 | 하는 일 | Python |
|---|---|---|
| `structure_flow/system_server.py` | 인식 전체, 경로 충돌 위험 예측기, 회피 동작 생성기, 후보 동작 안전 필터 (GPU) | 3.11 |
| `structure_flow/model_server.py` | 주차 궤적 생성기 (GPU) | 3.11 |
| `structure_flow/scene_server.py` | 에피소드 장면 구성(주차 칸, 장애물, 보행자), 충돌 없는 궤적 선택기 | 3.11 |
| `structure_flow/drive.py` | CARLA 클라이언트: 카메라, 주행 모드 전환기, 경로 추종 제어기 | 3.7 |

## 준비

1. **CARLA 0.9.11**을 받아 서버를 켭니다([CARLA 릴리스](https://github.com/carla-simulator/carla/releases/tag/0.9.11)).
2. **BEV 시맨틱 분할기 가중치**(DDP 앞단, 434 MB)를 받습니다. git 파일 크기 한도를 넘어 [Release v1.0](https://github.com/kang-jun-mo12/dual-flow-parking/releases/tag/v1.0)에 올려 두었습니다. SHA-256은 `556bab3150757fe01c11f2d4cf0030183620727f545a1c2386cbfcc4738dfdd5`입니다.

   ```bash
   curl -L -o weights/ddp_frontend.pt https://github.com/kang-jun-mo12/dual-flow-parking/releases/download/v1.0/ddp_frontend.pt
   ```

3. **Python 환경 두 개**를 준비합니다. 모델 프로세스는 Python 3.11(`requirements.txt`), CARLA 클라이언트는 Python 3.7(numpy, pillow)입니다. CARLA 0.9.11의 egg가 Python 3.7 전용이기 때문입니다.

객체 검출기 가중치와 깊이 추정기 코드는 저장소에 들어 있고, 깊이 추정기 가중치(131 MB)는 처음 실행할 때 Hugging Face에서 자동으로 받습니다.

## 주행

```bash
export CARLA_EGG=path/to/carla-0.9.11-py3.7-win-amd64.egg PY311=python PY37=python3.7
./run_system.sh runs/demo 2000          # 학습 장면 하나를 주행
```

결과는 `runs/demo/` 아래 에피소드 폴더의 `meta.json`(결과)과 `frames.json`(10 Hz 기록)에 남습니다. `WATCH=1`을 주면 서버 화면이 차를 위에서 따라갑니다.

## 벤치마크

```bash
./run_benchmark.sh runs/bench 2000                       # 128회
python tools/bench_summary.py runs/bench                  # 성공률, 사례별 결과
python tools/bench_gifs.py runs/bench runs/bench_gif --named    # 에피소드마다 위에서 본 GIF
ORACLE=1 ./run_benchmark.sh runs/oracle 2000    # 전문가 주행: 모든 에피소드가 주차 가능한지 확인
python tools/export_episodes.py runs/bench runs/bench_episodes.csv   # 에피소드별 결과 CSV
```

구성 요소 비교(ablation)는 같은 명령에 옵션만 더합니다.

```bash
NOFLOW=1 ./run_benchmark.sh runs/abl_no_policy 2000                        # 회피 동작 생성기 없음
FLOW_RISK=rule FLOW_GATE_WALKERS=perceived ./run_benchmark.sh runs/abl_rule 2000   # 위험 예측기 대신 규칙 판정
SYSTEM_ARGS="--evade 0" ./run_benchmark.sh runs/abl_short 2000             # 안전 필터 단기 검사만
SYSTEM_ARGS="--evade -1" ./run_benchmark.sh runs/abl_no_filter 2000        # 안전 필터 없음
FPS_YIELD=1 ./run_benchmark.sh runs/yield_rule 2000                        # 회피 동작 생성기 대신 양보(정지·대기) 규칙
```

`FPS_YIELD=1`은 회피 동작 생성기를 쓰지 않고, 카메라 인식으로 판정한 보행자나 통로의 정적 물체가 주차 계획의 3초 안에 걸리면 차를 세웁니다. 시스템 서버의 `yield_rule`과 감독기의 `yield_decide`에 있습니다. 시드는 `MODEL_ARGS="--seed 1"`처럼 주차 모델의 샘플링 시드로 바꿉니다.

자차 위치를 odometry로 추정하는 실험은 `ODOMETRY`로 켭니다. 값은 `바퀴 거리 스케일 오차(비율),요 레이트 바이어스(°/s),요 레이트 잡음(°/s, 1σ),바퀴 속도 잡음(비율, 1σ)`이고, 스케일 오차와 바이어스의 부호는 에피소드마다 무작위로 정합니다. 다섯 번째 값을 붙이면(`ODOMETRY=0.01,0.05,0.1,0.01,1`) 오차 크기는 그대로 두고 센서 오차의 난수만 바뀝니다. 시드 반복에는 이것을 회피 동작 생성기의 `SYSTEM_ARGS="--seed 1"`과 함께 씁니다. `frames.json`의 `est`에 추정 자세가, `meta.json`의 `odometry`에 설정과 뽑힌 오차가 남습니다.

```bash
ODOMETRY=0.01,0.05,0.1,0.01 ./run_benchmark.sh runs/odo_calibrated 2000   # 상대 위치 추정, 보정 센서
ODOMETRY=0.03,0.2,0.3,0.03 ./run_benchmark.sh runs/odo_low_grade 2000     # 상대 위치 추정, 저정밀 센서 (오차 약 3배)
```

[무작위 경로 보행자 벤치마크](random_pedestrian_benchmark.md)는 `WALKERS=sfmrand`로 돌립니다. 장면은 `scripts/structure_flow/sfm_scene.py`, 보행자 모델은 `scripts/structure_flow/ped_sfm.py`에 있습니다. 반복 K는 장면 세트 K와 샘플링 시드 K를 짝지어 씁니다. 출발 자세 흔들기는 `START_JITTER=옆,앞뒤,방향`(m, m, °)으로 켭니다(`scripts/structure_flow/start_jitter.py`). 장면은 CARLA 없이 `tools/sfm_sim.py`로 미리 볼 수 있습니다. 이 도구는 기록된 주행을 그대로 재생하거나(`replay`), 보행자 앞에서 서 주는 차(`yieldrule`)나 통로를 걷는 보행자를 비켜 가는 차(`swerve`)로 재생합니다.

```bash
WALKERS=sfmrand ./run_benchmark.sh runs/sfm 2000                                          # 96회, 장면 세트 0
WALKERS=sfmrand SFM_SCENE_SEED=1 SYSTEM_ARGS="--seed 1" ./run_benchmark.sh runs/sfm_seed1 2000
START_JITTER=1.5,5,30 WALKERS=sfmrand ./run_benchmark.sh runs/sfm_pose 2000             # 출발 자세 흔들기
python tools/sfm_sim.py runs/sfm --k 0 --car yieldrule                                   # CARLA 없이 장면 점검
```

## 학습

```bash
./run_collect.sh data/round0 0                              # 0회차: 전문가 주행
./train_flow.sh train/flow0 data/round0                     # 회피 동작 생성기 학습
./run_collect.sh data/round1 1 train/flow0/best.pt          # 1회차: 학습한 생성기가 운전, 전문가가 라벨
./train_flow.sh train/flow1 data/round0 data/round1
./run_collect.sh data/round2 2 train/flow1/best.pt
./train_flow.sh train/flow2 data/round0 data/round1 data/round2   # 최종 회피 동작 생성기
./train_arbiter.sh train/risk data/round0 data/round1 data/round2  # 경로 충돌 위험 예측기
```

공개 가중치를 학습한 데이터(회피 동작 생성기, 경로 충돌 위험 예측기, BEV 점유·움직임 추정 네트워크)는 [학습 데이터](training_data.md)에서 받을 수 있습니다. 이 데이터로는 수집 없이 바로 학습할 수 있습니다.
