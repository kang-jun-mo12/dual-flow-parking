# DFP (Dual-Flow Parking)

**DFP: A Dual Flow-Matching Framework with Learned Risk-Aware Mode Switching for Vision-Based Autonomous Parking among Pedestrians and Obstacles**

[한국어 README](README.ko.md)

<p align="center"><img src="docs/demo/carla_sfm_steer_b.webp" width="880" alt="CARLA run: steering round random-route pedestrians, then parking"></p>

<p align="center">Steering round random-route pedestrians, then parking (<a href="docs/random_pedestrian_benchmark.md">random-route pedestrian benchmark</a>, scene set 1, n21, parked in 51.4 s, 2× speed)</p>

<p align="center"><img src="docs/demo/carla_sfm_steer_c.webp" width="880" alt="CARLA run: steering round random-route pedestrians, then parking"></p>

<p align="center">Steering round random-route pedestrians, then parking (scene set 2, n30, parked in 40.2 s, 2× speed)</p>

<p align="center">These two videos replay the benchmark logs (car and pedestrian positions) in CARLA.</p>

<p align="center"><img src="docs/demo/carla_pedestrian.webp" width="880" alt="CARLA run: pedestrian approaching from behind"></p>

<p align="center">Pedestrian approaching from behind (benchmark n14, 2× speed)</p>

<p align="center"><img src="docs/demo/carla_prop.webp" width="880" alt="CARLA run: static obstacle"></p>

<p align="center">Static obstacle (benchmark n12, 2× speed)</p>

<p align="center"><img src="docs/demo/carla_headon.webp" width="880" alt="CARLA run: head-on pedestrian"></p>

<p align="center">Head-on pedestrian (benchmark n13, 2× speed)</p>

<p align="center">The videos show a CARLA view following the car from above, for visualisation only; the system's only perception input is the six cameras on the car. The badge top right shows the current driving mode (blue: avoidance, green: parking).</p>

## Results

All three benchmarks use the evaluation setting of Dino-Diffusion Parking (DDP): the Town04_Opt parking lot in CARLA 0.9.11, 16 goal slots and 6 start positions.

**DDP parking benchmark without obstacles.** The parking trajectory generator alone, run through the DDP evaluation in its three weathers (Same, Mild, Large). Target success rate (TSR) over 384 episodes per weather.

| Method | Same | Mild | Large |
|---|---|---|---|
| **DFP parking trajectory generator** | **1.000** | **0.997** | **1.000** |
| DDP public checkpoint (our run, DDP evaluator) | 0.883 | 0.914 | 0.917 |
| CAA-Policy public checkpoint (our run, CAA evaluator†) | 0.880 | 0.372 | 0.219 |
| E2E Parking public checkpoint (our run) | 0.740 | 0.003 | 0.000 |

† The CAA evaluator unchanged except for its weather function, which we replaced to set the same three weathers (it otherwise runs one fixed weather, where it parks 0.867). It counts a success at the first frame inside the bounds, while the other evaluators require the car to stop there for two frames.

**DDP parking benchmark with pedestrians and obstacles.** Our extension of the same evaluation: six base cases with a pedestrian, a static obstacle or both (96 episodes) and two cases with several pedestrians at once (32 episodes), 128 episodes in the Same weather. Each configuration below was run with three sampling seeds (384 episodes).

| Configuration | Total | Six base cases | Several pedestrians |
|---|---|---|---|
| **DFP full system** | **361/384 (94.0%)** | **286/288** | **75/96** |
| Rule verdict in place of the risk predictor | 361/384 (94.0%) | 286/288 | 75/96 |
| Safety filter, short check only | 359/384 (93.5%) | 281/288 | 78/96 |
| Avoidance motion generator, regression head | 355/384 (92.4%) | 280/288 | 75/96 |
| Avoidance motion generator, CVAE head (post hoc) | 354/384 (92.2%) | 286/288 | 68/96 |
| Odometry pose, calibrated sensors | 347/384 (90.4%) | 281/288 | 66/96 |
| Avoidance motion generator, Diffusion head | 337/384 (87.8%) | 266/288 | 71/96 |
| No intent stage + CVAE (post hoc) | 324/384 (84.4%) | 255/288 | 69/96 |
| No intent stage + regression (post hoc) | 315/384 (82.0%) | 246/288 | 69/96 |
| No intent stage | 305/384 (79.4%) | 235/288 | 70/96 |
| No safety filter | 301/384 (78.4%) | 246/288 | 55/96 |
| No intent stage + Diffusion (post hoc) | 295/384 (76.8%) | 228/288 | 67/96 |
| Avoidance motion generator without DAgger | 253/384 (65.9%) | 207/288 | 46/96 |
| Hybrid A* + replanning, true map | 209/384 (54.4%) | 178/288 | 31/96 |
| Hybrid A* + replanning, perceived map | 204/384 (53.1%) | 178/288 | 26/96 |
| Odometry pose, low-grade sensors | 170/384 (44.3%) | 154/288 | 16/96 |
| DDP public checkpoint + yield rule | 85/384 (22.1%) | 85/288 | 0/96 |
| No avoidance motion generator (parking trajectory generator only) | 68/384 (17.7%) | 64/288 | 4/96 |
| Single model for parking and avoidance | 56/384 (14.6%) | 54/288 | 2/96 |
| Our parking trajectory generator + yield rule | 50/384 (13.0%) | 50/288 | 0/96 |

A difference counts only above 2 percentage points with a paired McNemar p < 0.05, a rule set before the measurements. By that rule the rule verdict, the short safety check and the regression and CVAE heads are not distinguishable from the full system; every other configuration parks less. Post hoc: added after the first results were seen. See [Obstacle benchmark](docs/obstacle_benchmark.md) for the definition and the full comparison.

Two pedestrians walking at the car one after the other (30/48) is the hardest case for every configuration. Without the avoidance motion generator the parking trajectory generator parks 17.7%, and a single model trained for both parking and avoidance 14.6%. Hybrid A* replanned every second parks 53–54% with either the perceived or the true map and cannot step aside from a pedestrian walking at the car. Removing the intent stage lowers the avoidance motion generator to 76.8–84.4% whatever its generator (Diffusion, regression, CVAE). See [search-based planning and other avoidance designs](docs/obstacle_benchmark.md#비교-탐색-기반-계획과-회피-동작-생성기의-다른-설계-same).

The two yield-rule baselines stop and wait while a perceived pedestrian or obstacle is in the parking plan's way, with no avoidance motion generator. Neither passes a pedestrian walking at the car or an obstacle blocking the aisle, and neither parks any several-pedestrian episode. DDP runs from its official code and weights; without obstacles it parks 21/24 here (87.5%), as in its own evaluation (88.3%). See [yield-rule baselines](docs/obstacle_benchmark.md#비교-주차-모델에-양보-규칙을-붙인-경우-same).

In these runs the system reads the ego pose from the simulator. Given the goal slot once at the start and then tracking its pose relative to the start by wheel odometry and a yaw-rate sensor (dead reckoning, calibrated-sensor noise), the full system parks 347/384 (90.4%); 281/288 in the six base cases, close to the simulator pose's 286/288, but 66/96 against 75/96 in the several-pedestrian cases. The DDP evaluator itself feeds noise-free ego motion. See [robustness to ego pose error](docs/obstacle_benchmark.md#자차-위치-추정-오차에-대한-견고성-same).

**DDP parking benchmark with random-route pedestrians.** To check that the results do not hold only for the obstacle benchmark's rule-placed cases, a second extension draws the pedestrians from a scene seed: the DDP evaluation's 96 episodes (no props) with 4-8 pedestrians each, walking on A* routes by the social force model whose equations and coefficients Moussaïd et al. (2009) fitted to experiments.
- 1-2 walk along the aisle (one coming towards the car, or one walking ahead of it) blind to the car: they walk into a car that only stops and waits, so the car has to go round them.
- The others go about their own errands or cross the car's way timed by where the car actually is (crossing, stepping out from between parked cars, passing behind the reversing car).
- Pedestrians do not yield to or step aside from a moving car, so a car that neither stops nor avoids hits them.
- Each repetition uses a different scene set (288 different scenes); all configurations see the same scenes.

All five configurations are measured from the DDP start pose and from a start pose randomly perturbed within ±1.5 m across, ±5 m along and ±30°. Success within 30 s, collisions and stuck episodes are counted from the unperturbed start.

| Configuration | DDP start pose | Perturbed start pose | Within 30 s | Pedestrian collisions (car standing) | Stuck |
|---|---|---|---|---|---|
| **DFP full system** | **258/288 (89.6%)** | **261/288 (90.6%)** | 10 | 22 (4) | 0 |
| Avoidance motion generator, regression head | 253/288 (87.8%) | 254/288 (88.2%) | 20 | 22 (7) | 7 |
| Avoidance motion generator, CVAE head | 244/288 (84.7%) | 245/288 (85.1%) | 8 | 11 (2) | 28 |
| Avoidance motion generator, Diffusion head | 236/288 (81.9%) | 243/288 (84.4%) | 13 | 24 (5) | 23 |
| DDP public checkpoint + yield rule | 72/288 (25.0%) | 29/288 (10.1%) | 41 | 209 (202) | 7 |

By the same rule as above, from the DDP start pose the regression (p = 0.55) and CVAE (p = 0.092) heads are not distinguishable from the full system, and the Diffusion head (p = 0.010) and DDP + yield rule park less. From the perturbed start only the regression head (p = 0.37) is not distinguishable; the CVAE (p = 0.037) and Diffusion (p = 0.027) heads and DDP + yield rule park less. The perturbation does not lower the success of the full system (p = 0.77) or of the three other heads, while DDP + yield rule drops from 72 to 29. DDP + yield rule parked 86.5% in the first version (pedestrians that pass and leave); here, even from the DDP start pose, most of its failures are pedestrians walking into the stopped car. The pedestrian model's equations, the scene composition, how the benchmark was designed and the perturbed-start results by distance and angle are in [random-route pedestrian benchmark](docs/random_pedestrian_benchmark.md) (Korean).

## Overview

DFP parks a car in reverse into a goal slot in a CARLA parking lot while avoiding pedestrians and static obstacles. Its inputs are six surround-view cameras and the vehicle state (pose and speed, read from the simulator or estimated by odometry); no path optimiser or search (such as A*) runs while driving.

Parking is handled by the **parking trajectory generator** and avoidance by the **avoidance motion generator**; both are flow-matching generative models. The **path conflict risk predictor** estimates whether the current parking path will be blocked, and the **driving mode switcher** uses that estimate to decide which of the two drives.

<p align="center"><img src="docs/figures/system_overview.png" width="100%" alt="DFP system overview"></p>
<p align="center">System overview, drawn from the real data of one decision step (0.2 s). Flame: trained in this work; snowflake: pretrained and frozen; gear: rule or geometry.</p>

| Stage | Module | Role |
|---|---|---|
| Perception | BEV semantic segmenter (DDP front-end), object detector (YOLO-World), depth estimator (UniDepth V2-S) | Frozen pretrained models: BEV segmentation, people and obstacle boxes, metric depth |
| | BEV projector | Lifts boxes and depth points into an 8-channel BEV grid (32 × 20 m, 0.1 m cells) |
| | BEV occupancy & motion network | Static occupancy, dynamic occupancy and velocity from the last 2 s of grids (trained) |
| | Pedestrian tracker, parked-vehicle occupancy map | People as tracks; parked cars accumulated in the lot frame |
| | Unified BEV scene representation | The common 12-channel input of the decision modules |
| Decision | Parking trajectory generator | Flow matching over the trajectory structure and its spline segments; 8 candidates, replanned every 1.6 s (trained) |
| | Collision-free trajectory selector | Keeps candidates that stop in the slot and clear parked cars; takes the medoid |
| | Path conflict risk predictor | P(pedestrian), P(obstacle) on the selected path within 3 s (trained) |
| | Avoidance motion generator | Chooses one of 8 avoidance intents, then generates 0.8 s action chunks by flow matching (trained) |
| Execution | Driving mode switcher | Switches between parking and avoidance with hysteresis; decides when parking resumes |
| | Candidate action safety filter | Rolls the 8 candidates out 4 s ahead and runs the first safe one |
| | Path tracking controller | Follows the parking path and its speed profile |

On an RTX 5070 Ti one decision step takes 160 ms on average (203 ms at the 95th percentile), and one parking plan 90 ms.

## Documentation

The detailed documents are written in Korean.

| Document | Contents |
|---|---|
| [Architecture and modules](docs/architecture.md) | Every module, the internal architecture of the four trained models, labels and training, the decision cycle, run time |
| [DDP parking benchmark without obstacles](docs/ddp_benchmark.md) | The parking trajectory generator against public checkpoints, Euler steps and replanning interval, output representation comparison |
| [Obstacle benchmark](docs/obstacle_benchmark.md) | Benchmark definition incl. the several-pedestrian cases, results over three seeds, ablation, single-model comparison, yield-rule baselines (incl. DDP), Hybrid A* and avoidance-design comparison, robustness to ego pose error, raw records |
| [Random-route pedestrian benchmark](docs/random_pedestrian_benchmark.md) | The social force model of Moussaïd et al. (2009) with its equations and coefficients, scenes that need a detour and how they were designed, a check without CARLA, three scene sets, start-pose perturbation, raw records |
| [Training data](docs/training_data.md) | Training data of the avoidance motion generator, the path conflict risk predictor and the BEV occupancy & motion network (Release training-data-v1), array formats, training commands |
| [Implementation and usage](docs/implementation.md) | Files, weights, processes, commands |
| [Benchmark GIFs](docs/benchmark_gifs/README.md) | The 96 episodes of the six base cases (Same, seed 0) from above |
| [Experiment notes](docs/experiments/) | DDP and CAA-Policy checkpoint evaluations, Euler and replanning sweep |

## Getting started

**Requirements**
1. CARLA 0.9.11 ([release](https://github.com/carla-simulator/carla/releases/tag/0.9.11)).
2. The BEV semantic segmenter weights (DDP front-end, 434 MB) from [Release v1.0](https://github.com/kang-jun-mo12/dual-flow-parking/releases/tag/v1.0); SHA-256 `556bab3150757fe01c11f2d4cf0030183620727f545a1c2386cbfcc4738dfdd5`.

   ```bash
   curl -L -o weights/ddp_frontend.pt https://github.com/kang-jun-mo12/dual-flow-parking/releases/download/v1.0/ddp_frontend.pt
   ```

3. Two Python environments: Python 3.11 for the model processes (`requirements.txt`) and Python 3.7 for the CARLA client (numpy, pillow), since the CARLA 0.9.11 egg supports Python 3.7 only.

The object detector weights and the depth estimator code are in the repository; the depth estimator weights (131 MB) are downloaded from Hugging Face on the first run.

**Drive one episode**

```bash
export CARLA_EGG=path/to/carla-0.9.11-py3.7-win-amd64.egg PY311=python PY37=python3.7
./run_system.sh runs/demo 2000          # drives one training scene
```

**Run the obstacle benchmark**

```bash
./run_benchmark.sh runs/bench 2000                       # 128 episodes
python tools/bench_summary.py runs/bench                  # success rate and per-case results
python tools/bench_gifs.py runs/bench runs/bench_gif --named    # a top-down GIF per episode
```

Ablation options and the training commands are in [Implementation and usage](docs/implementation.md); how to rerun the benchmark without obstacles is in [DDP parking benchmark without obstacles](docs/ddp_benchmark.md).

## Third-party code and models

- The BEV semantic segmenter is the perception front-end of the public DDP checkpoint, used frozen.
- `third_party/UniDepth/` is the unmodified `unidepth` package of [UniDepth](https://github.com/lpiccinelli-eth/UniDepth) (CC BY-NC 4.0); see [its note](third_party/UniDepth/SOURCE.md).
- The object detector is a YOLO-World v2 model with open-vocabulary prompts.
- The parking trajectory generator can be retrained with [model-factory](https://github.com/kang-jun-mo12/model-factory) (`models/K12_drop40_s1`).
