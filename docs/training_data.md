# 학습 데이터

학습한 세 모듈의 학습 데이터를 [Release training-data-v1](https://github.com/kang-jun-mo12/dual-flow-parking/releases/tag/training-data-v1)에 올렸습니다. 저장소의 `weights/` 가중치는 아래 데이터와 아래 명령으로 학습한 것입니다. 데이터에는 벤치마크 장면(장애물 확장 벤치마크·무작위 경로 보행자 벤치마크의 배치)이 들어 있지 않습니다. 다만 목표 칸은 벤치마크와 겹칠 수 있습니다. 주차 궤적 생성기의 학습 데이터는 [model-factory](https://github.com/kang-jun-mo12/model-factory)에 있습니다.

| 파일 | 모듈 | 가중치 | 크기 | 내용 |
|---|---|---|---|---|
| `avoidance_motion_generator_rows.npz` | 회피 동작 생성기 | `weights/avoidance_flow.pt` | 약 62 MB | 595 에피소드, 72,481 결정 단계 |
| `path_conflict_risk_predictor_rows.npz` | 경로 충돌 위험 예측기 | `weights/arbiter.pt` | 약 135 MB | 1,077 에피소드, 200,836 결정 단계 |
| `bev_occupancy_motion_episodes_part1.tar`, `_part2.tar` | BEV 점유·움직임 추정 네트워크 | `weights/bev_refiner.pt` | 합계 약 2 GB | 373 에피소드의 BEV 증거와 정답 BEV 재료 |
| `SHA256SUMS` | | | | 각 파일의 SHA-256 |

```bash
mkdir -p data/training && cd data/training
for f in avoidance_motion_generator_rows.npz path_conflict_risk_predictor_rows.npz \
         bev_occupancy_motion_episodes_part1.tar bev_occupancy_motion_episodes_part2.tar SHA256SUMS; do
  curl -L -O https://github.com/kang-jun-mo12/dual-flow-parking/releases/download/training-data-v1/$f
done
sha256sum -c SHA256SUMS
tar -xf bev_occupancy_motion_episodes_part1.tar && tar -xf bev_occupancy_motion_episodes_part2.tar
```

세 데이터 모두 목표 칸 19, 26, 34, 45의 에피소드를 검증용으로 떼어 두고 나머지로 학습합니다(학습 코드가 칸 번호로 나눕니다).

## 회피 동작 생성기

`run_collect.sh`로 모은 주행에서 [학습](implementation.md#학습)의 `training/build_rows.py flow`가 만드는 행 파일과 같은 형식입니다. 전문가 주행(0회차)과 DAgger 1·2회차를 합친 것이고, 날씨는 Same·Mild·Large 세 가지입니다.

```bash
cd scripts
python -u structure_flow/bev_flow.py train ../train/flow ../data/training/avoidance_motion_generator_rows.npz \
    --epochs 60 --no-previous --blind steer history --perceived 0.6
```

공개 가중치는 검증 점수가 가장 좋은 에폭(16)의 `best.pt`입니다.

| 배열 | 모양 | 뜻 |
|---|---|---|
| `pose`, `goal` | [N, 3] | 차 자세와 목표 자세 (x, y, yaw) |
| `static`, `static_perceived` | [N, 8000] | 정적 점유 격자: 정답, 카메라로 인식한 것 |
| `walkers`, `walkers_perceived` | [N, 3, 5] | 가까운 보행자 3명의 x, y, vx, vy, 유효 여부(차 기준): 정답, 인식한 것 |
| `perceived` | [N] | 이 행을 인식 입력으로 학습할 수 있는지 |
| `vector` | [N, 55] | 상태 벡터: 속도·조향·진행 방향, 목표 칸 위치, 통로 기준 위치, 직전 계획, 지난 1초의 자세, 직전 의도, 회피 시작 뒤 결정 수, 주차 궤적 생성기의 거부 여부 |
| `intent` | [N] | 전문가의 회피 의도 (`intents`의 순서: stage, wait, forward_left, forward_right, back_left, back_right, back_away, forward_away) |
| `actions`, `gears` | [N, 4, 2], [N, 4] | 전문가의 0.8 s 동작 묶음 (0.2 s × 4) |
| `trajectory`, `trajectory_mask` | [N, 15, 3], [N, 15] | 전문가가 앞으로 지나갈 자세 |
| `change` | [N] | 이 단계에서 의도가 바뀌었는지 |
| `episode`, `frame`, `t` | [N] | 에피소드 번호(`episodes`의 순서), 프레임, 시각 |
| `episodes` | JSON | 에피소드마다 `slot`, `case`, `flip`, `weather`, `dagger_round`, `rows` |

## 경로 충돌 위험 예측기

`training/build_rows.py arbiter`가 만드는 행 파일과 같은 형식입니다. 라벨은 시뮬레이터의 보행자·소품 위치로 판정한 "선택한 주차 경로가 3초 안에 보행자 / 소품과 만나는가"이고, 입력은 주행 중 위험 예측기가 실제로 보던 인식 결과입니다.

```bash
cd scripts
python -u structure_flow/bev_arbiter.py train ../train/risk ../data/training/path_conflict_risk_predictor_rows.npz \
    --epochs 14 --blind-ready
```

공개 가중치는 14에폭 `best.pt`입니다.

| 배열 | 모양 | 뜻 |
|---|---|---|
| `pose`, `goal` | [N, 3] | 차 자세와 목표 자세 |
| `static`, `walkers` | [N, 8000], [N, 3, 5] | 인식한 정적 점유 격자와 보행자 |
| `forecast` | [N, 31, 3] | 선택한 주차 경로의 앞으로 3초 |
| `planned`, `speed`, `reverse` | [N] | 경로가 있는지, 속도, 후진 여부 |
| `walker`, `prop` | [N] | 라벨: 3초 안에 보행자 / 소품과 만나는지 |
| `ready` | [N] | 라벨(주차 재개 판정): 그 단계에서 주차 궤적 생성기가 차를 넘겨받을 수 있었는지 (1 / 0, 묻지 않았으면 −1) |
| `conflict_time`, `gap` | [N] | 처음 만나는 시각과 그때의 간격 |
| `active`, `flow`, `refused_local` | [N] | 규칙 판정이 켜져 있었는지(0.6 s 유지 포함), 회피 동작 생성기가 운전했는지, 마지막으로 요청한 주차 계획이 들어갈 길을 찾지 못했고 차가 그 자리에 그대로 있는지 |
| `episode`, `t` | [N] | 에피소드 번호, 시각 |
| `episodes` | JSON | 에피소드마다 `slot`, `case`, `outcome`, `weather`, `rows` |

## BEV 점유·움직임 추정 네트워크

에피소드 폴더 373개(`ep번호_s목표칸_뒤집기`)입니다. 각 폴더에는 다음 세 파일이 있습니다.

- `bev_evidence.npz`: 고정된 인식 모델(BEV 시맨틱 분할기, 물체 검출기, 깊이 추정기)이 만든 0.2 s 간격의 증거 격자 `evidence` [T, 8, 320, 200]와 속도 `velocity` [T, 2, 320, 200]
- `meta.json`: 주차 차량·소품의 상자, 목표 자세, 출발 자세, 날씨
- `frames.json`: 프레임마다 차 자세와 보행자의 위치·속도

정답 BEV(정적 점유, 움직이는 물체 점유, 속도)는 학습 때 `structure_flow/bev_truth.py`가 `meta.json`과 `frames.json`으로 그립니다.

```bash
cd scripts
python -u structure_flow/bev_refiner.py train ../train/bev ../data/training/bev_occupancy_motion_episodes --epochs 12 --memory conv
```

공개 가중치는 12에폭 마지막 체크포인트(`last.pt`)입니다.
