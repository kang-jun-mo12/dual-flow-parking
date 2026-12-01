"""Offline run time of the final system's modules on this PC (no CARLA): one recorded lot episode's camera images fed
to the same code the servers run, frame by frame, one model at a time on an otherwise idle GPU.

  decision step (every 0.2 s, system_server.py): evidence BEV (DDP front end | YOLO-World + UniDepth + lifting),
      refiner + people, arbiter, avoidance Flow candidates, candidate safety filter (evasion.choose)
  parking plan (every 1.6 s, model_server.py + scene_server.py): DDP front end, Flow sampling (Euler 8 / 4),
      decoding the 8 candidates to paths

An episode is a folder of drive.py with its camera images (IMAGES=1): meta.json, frames.json, camera_*/NNNN.png.
usage (Python 3.11, from scripts/): python ../tools/time_modules.py EPISODE OUT.json
On this repository's PC: results/timing/rtx5070ti.json (README, run time).
"""
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
sys.path.insert(0, str(ROOT/'scripts'/'structure_flow'))
W = ROOT/'weights'
WARMUP = 10


def sync():
    torch.cuda.synchronize()
    return time.perf_counter()


def stats(values):
    v = np.asarray(values, float)*1000.
    return dict(n=len(v), mean=round(float(v.mean()), 1), median=round(float(np.median(v)), 1),
                p95=round(float(np.percentile(v, 95)), 1), max=round(float(v.max()), 1))


def main():
    episode, out = sys.argv[1], sys.argv[2]
    import bev_arbiter
    import bev_evidence as E
    import bev_flow_runtime
    import bev_perceived
    import bev_refiner
    import bev_truth as T
    import evasion
    import safety
    from open_frontend.tracker import Tracker
    from structure_flow.plan_server import Planner, decode
    from sync_flow.windows import target_features

    torch.manual_seed(0)
    evidence = E.Evidence()
    refiner = bev_refiner.load(str(W/'bev_refiner.pt'))
    perception = bev_perceived.Perception(model=refiner)
    tracker = Tracker()
    evidence.frontend.tracker = tracker
    arbiter = bev_arbiter.Runtime(str(W/'arbiter.pt'))
    flow = bev_flow_runtime.Runtime(str(W/'avoidance_flow.pt'), seed=0, fallback=True)
    planner = Planner(str(W/'parking_model.pt'), str(W/'ddp_frontend.pt'), 'ddp')

    scene = T.Scene(episode)
    with open(os.path.join(episode, 'meta.json'), encoding='utf-8') as stream:
        goal = json.load(stream)['goal']
    frames = list(range(0, len(scene), E.STEP))
    rows, plans = [], {8: [], 4: []}
    perception.reset()
    tracker.reset()
    for k, index in enumerate(frames):
        images = E.load_images(episode, index, evidence.G.CAMERAS)
        pose = [float(v) for v in scene.pose(index)]
        target = E.target_of(scene, index)
        t = float(scene.frames[index]['t'])
        row = {}
        began = sync()
        e, v, _, timing, _ = evidence(images, target, t, pose)
        row['evidence'] = sync()-began
        row.update(detect=timing['detect'], depth=timing['depth'], open_frontend=timing['total'], ddp=timing['ddp'])
        began = sync()
        static, walkers = perception.step(e, v, pose)
        row['refiner_people'] = sync()-began
        ahead = [scene.pose(min(index+j, len(scene)-1)) for j in range(31)]
        forecast = np.asarray([[p[0], p[1], math.radians(p[2])] for p in ahead], np.float32)
        frame = scene.frames[index]
        speed = float(frame.get('speed', 0.))
        began = sync()
        arbiter(pose, goal, static, walkers, forecast, True, speed, bool(frame.get('reverse', False)))
        row['arbiter'] = sync()-began
        world = dict(pose=pose, goal=goal, speed=speed, steer=float(frame.get('steer', 0.)),
                     reverse=bool(frame.get('reverse', False)), statics=[], history=[])
        info = dict(base_steer_normalized=float(frame.get('steer', 0.)), speed_kmh=3.6*speed,
                    control_direction=-1 if frame.get('reverse') else 1)
        seen = dict(static=static, walkers=walkers)
        began = sync()
        proposed = flow.candidates(world, info, [], seen)
        row['flow_candidates'] = sync()-began
        began = sync()
        mask200, moving = safety.perceived_scene(seen, pose)
        evasion.choose(proposed, info, mask200, moving)
        row['safety_filter'] = sync()-began
        flow.executed(proposed[0]['actions'], proposed[0]['gears'], proposed[0]['intent'])
        rows.append(row)

        if k % 4 == 0:          # the parking plan: the same images, Euler 8 then 4
            state = dict(target=target, speed=speed, steer=float(frame.get('steer', 0.)), reverse=bool(frame.get('reverse', False)))
            for steps in (8, 4):
                import dataclasses
                changed = dataclasses.replace(planner.model.cfg, euler_steps=steps)
                for module in planner.model.modules():
                    if getattr(module, 'cfg', None) is not None:
                        module.cfg = changed
                planner.cfg = changed
                cfg = planner.cfg
                with torch.no_grad():
                    began = sync()
                    bev, seg = planner.perceive(images, state)
                    perceived = sync()
                    x, y, yaw = state['target']
                    tf = target_features((x, y, np.radians(yaw)), cfg)
                    ego = np.array([state['speed']/cfg.max_speed_mps, state['steer'], float(state['reverse'])], np.float32)
                    scene_in = torch.as_tensor(seg)[None].cuda() if cfg.condition == 'seg' else bev
                    latents, structures, _ = planner.model.sample(scene_in, torch.as_tensor(tf)[None].cuda(),
                                                                   torch.as_tensor(ego)[None].cuda())
                    sampled = sync()
                    latents, structures = latents.cpu().numpy(), structures.cpu().numpy()
                    for latent, h in zip(latents, structures):
                        decode(latent, int(h), state['speed'], cfg)
                    decoded = sync()
                plans[steps].append(dict(ddp=perceived-began, sample=sampled-perceived, decode=decoded-sampled,
                                         all=decoded-began))
        if k % 20 == 0:
            print(k, len(frames), {n: round(1000*x, 1) for n, x in row.items()}, flush=True)

    rows = rows[WARMUP:]
    keys = list(rows[0])
    result = dict(gpu=torch.cuda.get_device_name(0), torch=torch.__version__, episode=os.path.basename(episode),
                  decision_steps=len(rows), warmup=WARMUP,
                  decision={k: stats([r[k] for r in rows]) for k in keys},
                  decision_total=stats([r['evidence']+r['refiner_people']+r['arbiter']+r['flow_candidates']+r['safety_filter']
                                        for r in rows]),
                  plan={str(s): {k: stats([p[k] for p in plans[s][2:]]) for k in plans[s][0]} for s in plans})
    with open(out, 'w') as stream:
        json.dump(result, stream, indent=1)
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main()
