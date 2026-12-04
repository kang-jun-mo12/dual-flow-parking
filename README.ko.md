# DFP (Dual-Flow Parking)

**DFP: A Dual Flow-Matching Framework with Learned Risk-Aware Mode Switching for Vision-Based Autonomous Parking among Pedestrians and Obstacles**

[English README](README.md)

<p align="center"><img src="docs/demo/carla_obstacle.webp" width="880" alt="CARLA 주행: 정적 장애물 + 횡단 보행자"></p>

<p align="center">정적 장애물 + 횡단 보행자 (벤치마크 n05, 회피 정책 시드 1, 2배속)</p>

<p align="center"><img src="docs/demo/carla_pedestrian.webp" width="880" alt="CARLA 주행: 후방 접근 보행자"></p>

<p align="center">후방 접근 보행자 (벤치마크 n14, 2배속)</p>

<p align="center"><img src="docs/demo/carla_prop.webp" width="880" alt="CARLA 주행: 정적 장애물"></p>

<p align="center">정적 장애물 (벤치마크 n12, 2배속)</p>

<p align="center"><img src="docs/demo/carla_headon.webp" width="880" alt="CARLA 주행: 정면 접근 보행자"></p>

<p align="center">정면 접근 보행자 (벤치마크 n13, 2배속)</p>

<p align="center">왼쪽은 차를 위에서 따라가며 찍은 CARLA 화면으로, 보기 위해서만 씁니다. 오른쪽 카메라 6장이 시스템의 실제 입력입니다. 위쪽 표시는 지금 어느 모드로 달리는지(파랑: 회피 주행, 초록: 주차 주행)를 나타냅니다.</p>

## 성능 요약

두 벤치마크 모두 DDP(Dino-Diffusion Parking)의 평가 환경을 씁니다. CARLA 0.9.11의 Town04_Opt 주차장에서 목표 칸 16개, 출발점 6곳, 날씨 3종(Same, Mild, Large)으로 평가합니다.

**장애물 없는 DDP 주차 벤치마크.** 주차 궤적 생성기만 돌려 DDP 평가를 그대로 수행했습니다. 값은 날씨마다 384회의 주차 성공률(TSR)입니다.

| 방법 | Same | Mild | Large |
|---|---|---|---|
| **DFP 주차 궤적 생성기** | **1.000** | **0.997** | **1.000** |
| DDP 공개 체크포인트 (직접 측정, DDP 평가기) | 0.883 | 0.914 | 0.917 |
| CAA-Policy 공개 체크포인트 (직접 측정, CAA 평가기†) | 0.880 | 0.372 | 0.219 |
| E2E Parking 공개 체크포인트 (직접 측정) | 0.740 | 0.003 | 0.000 |

† CAA 평가기에서 날씨 설정 함수만 바꿔 같은 날씨 3종을 넣었습니다. 바꾸지 않으면 날씨 1종으로 고정되며, 그 날씨에서는 0.867이었습니다. CAA 평가기는 기준 안에 처음 들어온 프레임을 성공으로 세고, 나머지 평가기는 기준 안에서 2프레임 정지해야 성공입니다.

**장애물 확장 DDP 주차 벤치마크.** 같은 평가에 보행자와 정적 장애물이 나오는 사례 6종을 더한 자체 벤치마크이고, 전체 시스템으로 주행했습니다. 날씨마다 96회를 회피 정책의 샘플링 시드 3개로 재서, 날씨마다 288회입니다.

| 구성 | Same | Mild | Large | 전체 |
|---|---|---|---|---|
| **DFP 전체 시스템** | **286/288 (99.3%)** | **282/288 (97.9%)** | **283/288 (98.3%)** | **851/864 (98.5%)** |
| 이 시스템의 주차 궤적 생성기 + 양보 규칙 | 50/288 (17.4%) | – | – | – |
| DDP 공개 체크포인트 + 양보 규칙 | 85/288 (29.5%) | – | – | – |

모듈을 하나씩 빼거나 바꾼 비교(ablation)는 Same 날씨에서 같은 시드 3개로 따로 쟀습니다. 회피 정책을 빼고 주차 궤적 생성기만 쓰면 22.2%, 주차와 회피를 한 모델로 학습하면 18.8%로 떨어집니다. 전체 비교는 [장애물 확장 벤치마크 문서](docs/obstacle_benchmark.md)에 있습니다.

학습한 회피 정책 대신 Hybrid A*로 1초마다 다시 계획하면 인식 지도와 정답 지도 모두 59/96(61.5%)이었고, 다가오는 보행자를 비켜 가지 못했습니다. 회피 정책에서 의도 단계를 빼면 235/288(81.6%), 생성 방식을 Diffusion으로 바꾸면 266/288(92.4%), 회귀로 바꾸면 280/288(97.2%)이었습니다. 회귀만 이 시스템(286/288)과 통계적으로 구분되지 않았습니다. 자세한 내용은 [탐색 기반 계획과 회피 정책의 다른 설계](docs/obstacle_benchmark.md#비교-탐색-기반-계획과-회피-정책의-다른-설계-same)에 있습니다.

두 기준선은 회피 정책 없이, 인식된 보행자나 장애물이 주차 계획에 걸리면 멈춰 기다립니다(양보 규칙). 차를 향해 걸어오는 보행자와 통로를 막은 장애물은 어느 쪽도 지나가지 못했습니다. DDP는 공식 코드와 가중치로 돌렸고, 장애물이 없을 때 이 환경에서 21/24(87.5%)를 주차해 DDP 자체 평가(88.3%)와 같았습니다. 자세한 내용은 [양보 규칙 기준선](docs/obstacle_benchmark.md#비교-주차-모델에-양보-규칙을-붙인-경우-same)에 있습니다.

이 측정들에서 자차 위치는 시뮬레이터에서 받았습니다. 목표 칸 위치만 출발할 때 한 번 받고, 그 뒤로는 출발점 기준 상대 위치를 바퀴 odometry와 요 레이트 센서로 계속 쌓아 추정하게 하면(보정된 센서 수준의 오차), 전체 시스템은 281/288(97.6%, Same, 시드 3개)을 주차합니다. 시뮬레이터 위치로는 286/288이었습니다. DDP 평가기도 잡음 없는 자차 움직임을 씁니다. 자세한 내용은 [자차 위치 추정 오차에 대한 견고성](docs/obstacle_benchmark.md#자차-위치-추정-오차에-대한-견고성-same)에 있습니다.

## 개요

DFP(Dual-Flow Parking)는 CARLA 주차장에서 보행자와 정적 장애물을 피하면서 목표 칸에 후진 주차하는 시스템입니다. 입력은 차 둘레의 카메라 6대와 차량 상태(위치와 속도, 시뮬레이터에서 받거나 odometry로 추정)뿐이고, 주행 중에 경로 최적화기나 탐색 알고리즘(A* 등)을 쓰지 않습니다.

주차는 **주차 궤적 생성기**가, 회피는 **의도 조건부 회피 정책**이 맡으며, 두 모델 모두 Flow 매칭 생성 모델입니다. **경로 충돌 위험 예측기**가 지금의 주차 경로가 막힐지를 예측하고, **주행 모드 전환기**가 그 예측을 받아 어느 쪽이 운전할지 정합니다.

<p align="center"><img src="docs/figures/system_overview.png" width="100%" alt="DFP 시스템 구조도"></p>
<p align="center">시스템 구조도. 한 결정 주기(0.2초)의 실제 데이터로 그렸습니다. 불꽃은 이 연구에서 학습한 모듈, 눈송이는 사전 학습 후 고정한 모듈, 톱니는 규칙·기하 모듈입니다.</p>

| 단계 | 모듈 | 역할 |
|---|---|---|
| 인식 | BEV 시맨틱 분할기(DDP 앞단), 객체 검출기(YOLO-World), 깊이 추정기(UniDepth V2-S) | 사전 학습 후 고정한 모델. BEV 분할, 사람·장애물 상자, 거리 |
| | BEV 투영기 | 상자와 깊이 점을 8채널 BEV 격자(32 × 20 m, 한 칸 0.1 m)에 옮겨 찍음 |
| | BEV 점유·움직임 추정 네트워크 | 최근 2초의 격자에서 정적 점유, 동적 점유, 속도를 추정 (학습) |
| | 보행자 추적기, 주차 차량 점유 지도 | 보행자를 사람 단위로 추적하고, 주차 차량을 주차장 좌표에 누적 |
| | 통합 BEV 장면 표현 | 판단 모듈의 공통 입력인 12채널 BEV |
| 판단 | 주차 궤적 생성기 | 궤적 구조와 구간별 스플라인 계수를 Flow 매칭으로 생성. 후보 8개, 1.6초마다 재계획 (학습) |
| | 충돌 없는 궤적 선택기 | 목표 칸에 멈추고 주차 차량과 겹치지 않는 후보 중 medoid를 고름 |
| | 경로 충돌 위험 예측기 | 선택된 경로를 3초 따라갈 때의 P(보행자), P(장애물) (학습) |
| | 의도 조건부 회피 정책 | 회피 의도 8가지 중 하나를 고르고 0.8초 동작을 Flow 매칭으로 생성 (학습) |
| 실행 | 주행 모드 전환기 | 두 문턱으로 주차·회피 주행을 바꾸고, 주차 재개 시점을 판정 |
| | 후보 동작 안전 필터 | 후보 8개를 4초 앞까지 굴려 보고 첫 안전 후보를 실행 |
| | 경로 추종 제어기 | 주차 경로와 속도 시간표를 따라감 |

RTX 5070 Ti에서 결정 1회는 평균 160 ms(95% 203 ms), 주차 궤적 계획 1회는 90 ms가 걸립니다.

## 문서

| 문서 | 내용 |
|---|---|
| [아키텍처 및 모듈 설명](docs/architecture.md) | 모듈별 기능, 학습한 네 모델의 내부 구조, 라벨과 학습, 결정 주기, 실행 시간 |
| [장애물 없는 DDP 주차 벤치마크](docs/ddp_benchmark.md) | 주차 궤적 생성기와 공개 체크포인트 비교, Euler 스텝·재계획 간격, 출력 방식 비교 |
| [장애물 확장 DDP 주차 벤치마크](docs/obstacle_benchmark.md) | 벤치마크 정의, 시드 3개 결과, 구성 요소 비교, 단일 모델 비교, 양보 규칙 기준선(DDP 포함), Hybrid A*·회피 정책 설계 비교, 자차 위치 오차 견고성, 측정 기록 |
| [구현과 실행](docs/implementation.md) | 파일, 가중치, 프로세스, 실행·학습 명령 |
| [벤치마크 96회 주행 영상](docs/benchmark_gifs/README.md) | Same 96회(시드 0)를 위에서 본 GIF |
| [실험 기록](docs/experiments/) | DDP·CAA-Policy 공개 체크포인트 평가, Euler·재계획 실험 |

## 시작하기

**준비**
1. CARLA 0.9.11을 받아 서버를 켭니다([CARLA 릴리스](https://github.com/carla-simulator/carla/releases/tag/0.9.11)).
2. BEV 시맨틱 분할기 가중치(DDP 앞단, 434 MB)를 [Release v1.0](https://github.com/kang-jun-mo12/dual-flow-parking/releases/tag/v1.0)에서 받습니다. SHA-256은 `556bab3150757fe01c11f2d4cf0030183620727f545a1c2386cbfcc4738dfdd5`입니다.

   ```bash
   curl -L -o weights/ddp_frontend.pt https://github.com/kang-jun-mo12/dual-flow-parking/releases/download/v1.0/ddp_frontend.pt
   ```

3. Python 환경 두 개를 준비합니다. 모델 프로세스는 Python 3.11(`requirements.txt`), CARLA 클라이언트는 Python 3.7(numpy, pillow)입니다. CARLA 0.9.11의 egg가 Python 3.7 전용이기 때문입니다.

객체 검출기 가중치와 깊이 추정기 코드는 저장소에 들어 있고, 깊이 추정기 가중치(131 MB)는 처음 실행할 때 Hugging Face에서 자동으로 받습니다.

**주행**

```bash
export CARLA_EGG=path/to/carla-0.9.11-py3.7-win-amd64.egg PY311=python PY37=python3.7
./run_system.sh runs/demo 2000          # 학습 장면 하나를 주행
```

**장애물 확장 벤치마크**

```bash
./run_benchmark.sh runs/bench/same same 2000              # 96회, 날씨 same
python tools/bench_summary.py runs/bench/same             # 성공률, 사례별 결과
python tools/bench_gifs.py runs/bench/same runs/bench/gif --named    # 에피소드마다 위에서 본 GIF
```

구성 요소 비교 옵션과 학습 명령은 [구현과 실행](docs/implementation.md)에, 장애물 없는 벤치마크를 다시 재는 방법은 [장애물 없는 DDP 주차 벤치마크](docs/ddp_benchmark.md)에 있습니다.

## 외부 코드와 모델

- BEV 시맨틱 분할기는 DDP 공개 체크포인트의 인식 앞단을 고정해 씁니다.
- `third_party/UniDepth/`는 [UniDepth](https://github.com/lpiccinelli-eth/UniDepth)의 `unidepth` 패키지를 고치지 않고 옮긴 것입니다(CC BY-NC 4.0). 자세한 내용은 [출처 설명](third_party/UniDepth/SOURCE.md)에 있습니다.
- 객체 검출기는 찾을 대상을 글자로 지정하는 YOLO-World v2 모델입니다.
- 주차 궤적 생성기는 [model-factory](https://github.com/kang-jun-mo12/model-factory)(`models/K12_drop40_s1`)로 다시 학습할 수 있습니다.
