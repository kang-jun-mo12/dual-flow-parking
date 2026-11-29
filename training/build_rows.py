"""Training rows of the avoidance Flow and of the arbiter from the runs of system_server.py --teacher.

flow OUT.npz ROOT [ROOT ...] [--old ROWS.npz]   one row per decision of the Flow (flow_decisions.npz: the state the
    decision is for, its perceived and its true BEV, the teacher's label); --old: the rows of earlier rounds (their own
    format, bev_flow_data.py) go in as well, without the ones that lead to the old, wider handing-over range.
arbiter OUT.npz ROOT [ROOT ...] [--old ROWS.npz]   one row per decision step of the whole episode (steps.npz: perceived
    static mask and people, the car's forecast along its plan) with the rule's verdict on the simulator's objects
    (frames.json gate).
usage (Python 3.11): python training/build_rows.py flow|arbiter OUT.npz ROOT ... [--old ROWS.npz]
"""
import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np

S = Path(__file__).resolve().parents[1]/'scripts'
sys.path[:0] = [str(S), str(S/'structure_flow'), str(Path(__file__).resolve().parent)]
import bev_flow_data as D          # noqa: E402

EXAMPLES = 5        # rows before a collision that are left out: nothing helps any more
WALKER_FAR = 15.    # m: rows with no walker nearer are labelled anew from the state alone (relabel_all)


def prop_futures(pose, props):
    """The episode's props (meta.json, world) as the teacher reads them at pose: standing, in the car frame
    (supervisor.prop_futures)."""
    import math
    c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    out = []
    for p in props:
        dx, dy = p['x']-pose[0], p['y']-pose[1]
        half = .5*math.hypot(p['length'], p['width'])
        out.append(dict(positions=[[c*dx+s*dy, -s*dx+c*dy]]*41, half_length=half, half_width=half, static=True))
    return out


def relabel(pose, goal, static, vector, props=()):
    """The teacher's label of a row that leads to the start of the reverse parking, made anew from what the row holds:
    (actions, gears) or None where the teacher has nothing there any more."""
    import math
    import safety
    import teacher
    import bev_truth as T
    mask, _ = safety.perceived_scene(dict(static=np.unpackbits(static).reshape(T.ROWS, T.COLS).astype(bool), walkers=np.zeros((0, 5))), pose)
    gx, gy = D.to_ego(pose, goal[0], goal[1])
    local = [gx, gy, (float(goal[2])-math.radians(pose[2])+math.pi) % (2*math.pi)-math.pi]
    state = dict(speed_kmh=abs(float(vector[0]))*3.*3.6, control_direction=1 if vector[2] > 0 else -1, steer_now=float(vector[1]),
                 base_steer_normalized=float(vector[3]), gear_request_confirm_s=0., gear_min_hold_s=0., gear_shift_settle_s=0.,
                 refused=len(vector) > 54 and float(vector[54]) > .5)
    if props:       # a prop on the way to the start point is gone round (teacher.prop_ahead), else the stage
        actions, gears, reason = teacher.decide(state, mask, prop_futures(pose, props), local, {})
    else:
        (actions, gears), reason = teacher.stage(local, {}, state, mask)[0]
    return np.asarray(actions, np.float32), np.asarray(gears, np.int64), reason


def relabel_all(arrays, episodes=()):
    """The stage rows (intent 0) labelled anew by the current teacher; with the episode's props where its meta.json
    is at hand (a prop on the stage line is gone round, teacher.prop_ahead)."""
    changed = kept = other = 0
    good = np.ones(len(arrays['intent']), bool)
    props = {}
    for k, e in enumerate(episodes):
        meta = Path(e.get('folder', ''))/'meta.json' if e.get('folder') else None
        props[k] = json.loads(meta.read_text()).get('props', []) if meta is not None and meta.exists() else []
    # the rows to label anew: every stage row; and in the scenes with props, every row with no walker within
    # WALKER_FAR - the teacher's prop detour keeps a memory (stop until at rest, back on for room) a student without
    # one cannot follow (rows of a car going forwards beside the prop labelled 'prop_stop_to_turn' among the
    # 'prop_detour_right' ones made the Flow go and stop every 2 s): labelled from the state alone, as the stage rows
    walkers = arrays['walkers']
    far = ~np.any((walkers[:, :, 4] > .5) & (np.hypot(walkers[:, :, 0], walkers[:, :, 1]) < WALKER_FAR), 1)
    has_props = np.array([bool(props.get(int(e))) for e in arrays['episode']])
    for i in np.flatnonzero((arrays['intent'] == 0) | (far & has_props)):
        near = [p for p in props.get(int(arrays['episode'][i]), []) if abs(p['x']-arrays['pose'][i][0])+abs(p['y']-arrays['pose'][i][1]) < 24.]
        if arrays['intent'][i] != 0 and not near:
            continue
        actions, gears, reason = relabel(arrays['pose'][i], arrays['goal'][i], arrays['static'][i], arrays['vector'][i], near)
        if reason == 'stage_blocked':
            good[i] = False
            continue
        intent = D.intent_of(str(reason), int(gears[0]))
        if gears[0] != arrays['gears'][i][0] or intent != arrays['intent'][i]:
            changed += 1
            arrays['trajectory_mask'][i] = 0.
        other += intent != arrays['intent'][i]
        kept += 1
        arrays['actions'][i], arrays['gears'][i], arrays['intent'][i] = actions, gears, intent
    print('rows relabelled', kept, 'changed', changed, 'now another intent', other, 'dropped', int((~good).sum()))
    return good


def relabel_back_aside(arrays, episodes=()):
    """The back-away rows (intent 6) near a walker labelled anew by the current teacher from the state alone; where it
    now backs onto a side lane (along_back_aside_left / _right) the row takes that intent and chunk - the old name had
    no side and the student backed straight. Other rows keep their label."""
    import math
    import safety
    import teacher
    import bev_truth as T
    from scenes import PEDESTRIAN_HALF_M
    props = {}
    for k, e in enumerate(episodes):
        meta = Path(e.get('folder', ''))/'meta.json' if e.get('folder') else None
        props[k] = json.loads(meta.read_text()).get('props', []) if meta is not None and meta.exists() else []
    walkers = arrays['walkers']
    near = np.any((walkers[:, :, 4] > .5) & (np.hypot(walkers[:, :, 0], walkers[:, :, 1]) < WALKER_FAR), 1)
    done = sides = 0
    steps = np.arange(41)[:, None]*.1
    for i in np.flatnonzero((arrays['intent'] == 6) & near):
        pose, goal, vector = arrays['pose'][i], arrays['goal'][i], arrays['vector'][i]
        mask, _ = safety.perceived_scene(dict(static=np.unpackbits(arrays['static'][i]).reshape(T.ROWS, T.COLS).astype(bool),
                                              walkers=np.zeros((0, 5))), pose)
        gx, gy = D.to_ego(pose, goal[0], goal[1])
        local = [gx, gy, (float(goal[2])-math.radians(pose[2])+math.pi) % (2*math.pi)-math.pi]
        state = dict(speed_kmh=abs(float(vector[0]))*3.*3.6, control_direction=1 if vector[2] > 0 else -1, steer_now=float(vector[1]),
                     base_steer_normalized=float(vector[3]), gear_request_confirm_s=0., gear_min_hold_s=0., gear_shift_settle_s=0.)
        futures = [dict(positions=(w[:2]+steps*w[2:4]).tolist(), half_length=PEDESTRIAN_HALF_M, half_width=PEDESTRIAN_HALF_M)
                   for w in walkers[i] if w[4] > .5]
        near_props = [p for p in props.get(int(arrays['episode'][i]), []) if abs(p['x']-pose[0])+abs(p['y']-pose[1]) < 24.]
        actions, gears, reason = teacher.decide(state, mask, futures+prop_futures(pose, near_props), local, {})
        done += 1
        if not str(reason).startswith('along_back_aside_'):
            continue
        sides += 1
        arrays['actions'][i], arrays['gears'][i] = np.asarray(actions, np.float32), np.asarray(gears, np.int64)
        arrays['intent'][i] = D.intent_of(str(reason), int(gears[0]))
        arrays['trajectory_mask'][i] = 0.
    print('back-away rows near a walker', done, 'now backing onto a side lane', sides)


def vec(v):
    """A row's vector at today's length (rows from before the `refused` input: not refused)."""
    v = np.asarray(v, np.float32)
    return v if v.shape[-1] >= D.VEC else np.concatenate((v, np.zeros(v.shape[:-1]+(D.VEC-v.shape[-1],), np.float32)), -1)


def folders(roots):
    out = []
    for root in roots:
        out += sorted(p for p in Path(root).iterdir() if (p/'meta.json').exists() and (p/'frames.json').exists())
    if os.environ.get('ROWS_NO_BENCHMARK') == '1':
        # the clean data set: no episode of a benchmark slot (the even ones) nor of the benchmark's scenes - whatever
        # the folders hold
        kept = []
        for p in out:
            meta = json.loads((p/'meta.json').read_text())
            if meta.get('walker_scene') == 'ddpobs' or int(meta['slot']) % 2 == 0:
                continue
            kept.append(p)
        print('ROWS_NO_BENCHMARK: kept', len(kept), 'of', len(out), 'episodes', flush=True)
        out = kept
    return out


def flow_rows(folder):
    if not (folder/'flow_decisions.npz').exists():
        return None
    meta = json.loads((folder/'meta.json').read_text())
    # every array read once: z[key] of an .npz reads and unpacks the whole array at each access, and a row taken from it
    # keeps that copy alive - an episode of 400 decisions held 400 copies of its 3 MB masks (rowsH: out of memory)
    with np.load(folder/'flow_decisions.npz', allow_pickle=True) as archive:
        z = {k: archive[k] for k in archive.files}
    outcome = meta['result']['outcome']
    if outcome not in ('parked', 'handed') and bool(np.all(z['expert'])):
        return None
    n = len(z['t'])-(EXAMPLES if outcome == 'collision' else 0)
    rows = {k: [] for k in ('pose', 'goal', 'static', 'walkers', 'vector', 'actions', 'gears', 'intent', 'trajectory', 'trajectory_mask',
                            'change', 'frame', 't', 'static_perceived', 'walkers_perceived', 'perceived')}
    segment, last, still = None, None, 0
    for i in range(n):
        if z['segment'][i] != segment:
            segment, last = z['segment'][i], None
        intent = D.intent_of(str(z['target_source'][i]), int(z['target_gears'][i][0]))
        moving = np.any(np.abs(z['truth_walkers'][i][:, 2:4]) > .05) or abs(z['student_vector'][i][0]) > .02
        still = 0 if moving else still+1
        if not (still > D.STILL_KEPT and still % D.STILL_EVERY):
            rows['pose'].append(z['pose'][i])
            rows['goal'].append(meta['goal'])
            rows['static'].append(z['truth_static'][i])
            rows['walkers'].append(z['truth_walkers'][i])
            rows['vector'].append(vec(z['student_vector'][i]))
            rows['actions'].append(z['target_actions'][i])
            rows['gears'].append(z['target_gears'][i])
            rows['intent'].append(intent)
            rows['trajectory'].append(np.zeros((D.HORIZON, 3), np.float32))
            rows['trajectory_mask'].append(np.zeros(D.HORIZON, np.float32))
            rows['change'].append(last is not None and intent != last)
            rows['frame'].append(int(round(10*float(z['t'][i]))))
            rows['t'].append(float(z['t'][i]))
            rows['static_perceived'].append(z['student_static'][i])
            rows['walkers_perceived'].append(z['student_walkers'][i])
            rows['perceived'].append(True)
        last = intent
    if not rows['pose']:
        return None
    return rows, dict(name=meta['name'], n=meta['n'], slot=meta['slot'], flip=meta.get('flip', 0), case=meta.get('case'), folder=str(folder))


def build_flow(out, roots, old):
    data, episodes = {}, []
    if old:
        z = np.load(old, allow_pickle=True)
        known = json.loads(str(z['episodes']))
        keep = ~((z['intent'] == 0) & (z["vector"][:, 8] > .60) & (z["vector"][:, 8] < .85))
        print('old rows', len(keep), 'kept', int(keep.sum()))
        where = np.flatnonzero(keep)
        for k in ('pose', 'goal', 'static', 'walkers', 'vector', 'actions', 'gears', 'intent', 'trajectory', 'trajectory_mask', 'change',
                  'frame', 't', 'static_perceived', 'walkers_perceived', 'perceived'):
            data[k] = list(vec(z[k][where]) if k == 'vector' else z[k][where])
        owner = z['episode'][where]
        episodes = known
    else:
        owner = np.zeros(0, np.int32)
    owners = [owner]
    for folder in folders(roots):
        result = flow_rows(folder)
        if result is None:
            continue
        rows, info = result
        info['count'] = len(rows['intent'])
        owners.append(np.full(info['count'], len(episodes), np.int32))
        episodes.append(info)
        for k, v in rows.items():
            data.setdefault(k, []).extend(v)
    types = dict(pose=np.float32, goal=np.float32, walkers=np.float32, vector=np.float32, actions=np.float32, gears=np.int64, intent=np.int64,
                 trajectory=np.float32, trajectory_mask=np.float32, change=bool, frame=np.int32, t=np.float32, static=np.uint8,
                 static_perceived=np.uint8, walkers_perceived=np.float32, perceived=bool)
    arrays = {k: np.asarray(v, types[k]) for k, v in data.items()}
    arrays['episode'] = np.concatenate(owners)
    good = relabel_all(arrays, episodes)
    relabel_back_aside(arrays, episodes)
    arrays = {k: v[good] for k, v in arrays.items()}
    np.savez_compressed(out, episodes=json.dumps(episodes), intents=np.asarray(D.INTENTS), **arrays)
    print('rows', len(arrays['intent']), 'episodes', len(episodes), 'intents', np.bincount(arrays['intent'], minlength=8).tolist())


REAR_TO_CENTRE = 1.5        # benchmark.REAR_OFFSET: plans.npz keeps the rear axle, steps.npz the car's centre
REFUSED_NEAR = (.3, 1.)     # supervisor.REFUSED_NEAR
REFUSED_AWAY = 1.           # supervisor.REFUSED_AWAY


COMPETENT = (6.3, .6, 10.)          # supervisor.STAGE_MAX, and competent()'s lateral (m) and heading (deg)
START_BOX = (5., 6.3, .25, 4.)      # supervisor.STAGE_PAST, STAGE_MAX, STAGE_LATERAL, STAGE_HEADING: where the reverse parking starts
STANDING = .3                       # m/s


def competent(pose, goal):
    """supervisor.FlowDriver.competent of one step: where the parking model may take the car."""
    along, lateral, heading = D.stage_features(pose, goal)
    return along <= COMPETENT[0] and abs(lateral) <= COMPETENT[1] and abs(np.degrees(heading)) <= COMPETENT[2]


def ready_labels(folder, t, pose, goal=None, flow=None, speed=None, reverse=None):
    """Per decision step of an episode (t [n], pose [n, 3] x, y, yaw deg): ready - 1 / 0 as the parking model answered
    when it was asked for a plan within 0.25 s of the step (plans.npz: any source but `lost` is a way into the slot;
    the asks made while the Flow drove, FLOW_SHADOW, among them), -1 where it was not asked; refused_local - the last
    plan asked for to drive had no way in and the car is still where it was asked (supervisor.refused_local)."""
    ready, refused = -np.ones(len(t), np.int8), np.zeros(len(t), bool)
    # outside the range the parking model is competent in: not ready, asked or not (goal None: the first definition)
    # ... and only while the Flow drives (flow [n] bool): the parking model's own way into the slot leaves that range
    outside = np.zeros(len(t), bool) if goal is None else np.array([not competent(p, goal) for p in pose], bool)
    if flow is not None:
        outside &= np.asarray(flow, bool)
    if goal is not None and flow is not None and speed is not None and reverse is not None:        # the fourth definition
        f = np.array([D.stage_features(p, goal) for p in pose], float).reshape(-1, 3)
        along, lateral, heading = f[:, 0], np.abs(f[:, 1]), np.abs(np.degrees(f[:, 2]))
        start = (along >= START_BOX[0]) & (along <= START_BOX[1]) & (lateral <= START_BOX[2]) & (heading <= START_BOX[3]) \
            & (np.abs(np.asarray(speed, float)) < STANDING)
        on_aisle = (lateral <= COMPETENT[1]) & (heading <= COMPETENT[2])
        outside = np.where(np.asarray(flow, bool), ~start, on_aisle & ~np.asarray(reverse, bool) & ~start)
    ready[outside] = 0
    path = Path(folder)/'plans.npz'
    if not path.exists() or not len(t):
        return ready, refused
    z = np.load(path, allow_pickle=True)
    if 'source' not in z.files or not len(z['t']):
        return ready, refused
    at, ok = np.asarray(z['t'], float), np.array([str(v) != 'lost' for v in z['source']])
    real = ~np.asarray(z['flowing'], bool) if 'flowing' in z.files else np.ones(len(at), bool)
    rear = np.asarray(z['rear'], float)
    centre = rear[:, :2]+REAR_TO_CENTRE*np.stack((np.cos(rear[:, 2]), np.sin(rear[:, 2])), 1)
    t = np.asarray(t, float)
    for k in range(len(at)):
        i = int(np.argmin(np.abs(t-at[k])))
        if abs(t[i]-at[k]) <= .25 and not outside[i]:
            ready[i] = min(ready[i], int(ok[k])) if ready[i] >= 0 else int(ok[k])
    xy = np.asarray(pose, float)[:, :2]
    if goal is not None and flow is not None and speed is not None and reverse is not None:
        # a car the Flow holds standing in the start box: the answer of the ask nearest in time, made from the same place,
        # holds for the steps around it too (the asks come every 0.4 s, the steps every 0.2 s)
        for i in np.flatnonzero(start & np.asarray(flow, bool) & (ready < 0)):
            k = int(np.argmin(np.abs(at-t[i])))
            if abs(at[k]-t[i]) <= .6 and float(np.hypot(*(xy[i]-centre[k]))) <= .05:
                ready[i] = int(ok[k])
    asked = np.flatnonzero(real)
    last, left = None, False
    for i in np.argsort(t, kind='stable'):
        before = asked[at[asked] <= t[i]+.05]
        if len(before) and not ok[before[-1]]:
            k = before[-1]
            if k != last:
                last, left = k, False
            away = float(np.hypot(*(xy[i]-centre[k])))
            left = left or away >= REFUSED_AWAY        # ... until the car has left (supervisor.refused_local)
            turned = abs((float(pose[i][2])-np.degrees(rear[k, 2])+180.) % 360.-180.)
            refused[i] = bool(not left and away <= REFUSED_NEAR[0] and turned <= REFUSED_NEAR[1])
    return ready, refused


def build_arbiter(out, roots, old):
    keys = ('episode', 't', 'pose', 'goal', 'static', 'walkers', 'forecast', 'planned', 'speed', 'reverse', 'walker', 'prop', 'active', 'flow')
    data, episodes = {k: [] for k in keys}, []
    z = np.load(old, allow_pickle=True) if old else None
    if z is not None:
        episodes = json.loads(str(z['episodes']))
        for k in keys:
            data[k] = list(z[k])
    for folder in folders(roots):
        if not (folder/'steps.npz').exists():
            continue
        meta = json.loads((folder/'meta.json').read_text())
        frames = json.loads((folder/'frames.json').read_text())
        with np.load(folder/'steps.npz') as archive:       # read once (see flow_rows)
            s = {k: archive[k] for k in archive.files}
        kept = 0
        for i in range(len(s['t'])):
            index = int(round(10*float(s['t'][i])))
            gate = frames[index].get('gate') if index < len(frames) else None
            if not gate or abs(gate['t']-float(s['t'][i])) > .05:
                continue
            for k, v in (('episode', len(episodes)), ('t', float(s['t'][i])), ('pose', s['pose'][i]), ('goal', meta['goal']),
                         ('static', s['static'][i]), ('walkers', s['walkers'][i]), ('forecast', s['forecast'][i]),
                         ('planned', bool(s['planned'][i])), ('speed', float(s['speed'][i])), ('reverse', bool(s['reverse'][i])),
                         ('walker', bool(gate['walker'])), ('prop', any(str(c).startswith('prop') for c in gate['conflicts'])),
                         ('active', bool(gate['active'])), ('flow', frames[index]['controller'] == 'flow')):
                data[k].append(v)
            kept += 1
        if kept:
            episodes.append(dict(folder=str(folder), slot=int(meta['slot']), case=meta.get('case'), outcome=meta['result']['outcome'], rows=kept))
    types = dict(episode=np.int32, static=np.uint8, planned=bool, reverse=bool, walker=bool, prop=bool, active=bool, flow=bool)
    arrays = {k: np.asarray(v, types.get(k, np.float32)) for k, v in data.items()}
    # version 2 arbiter: is the parking model ready to take the car - of every episode, the old rows' as well, from its folder
    arrays['ready'], arrays['refused_local'] = -np.ones(len(arrays['t']), np.int8), np.zeros(len(arrays['t']), bool)
    for e, episode in enumerate(episodes):
        part = np.flatnonzero(arrays['episode'] == e)
        if len(part):
            arrays['ready'][part], arrays['refused_local'][part] = ready_labels(episode['folder'], arrays['t'][part], arrays['pose'][part],
                                                                                 arrays['goal'][part][0], arrays['flow'][part],
                                                                                 arrays['speed'][part], arrays['reverse'][part])
    extra = {}
    if z is not None:       # columns of the old rows only the evaluation reads
        for k in z.files:
            if k not in arrays and k != 'episodes' and z[k].ndim and len(z[k]) == len(z['t']):
                pad = np.zeros((len(arrays['t'])-len(z['t']),)+z[k].shape[1:], z[k].dtype)
                extra[k] = np.concatenate((z[k], pad))
    np.savez_compressed(out, episodes=json.dumps(episodes), **arrays, **extra)
    print('rows', len(arrays['t']), 'episodes', len(episodes), 'walker', int(arrays['walker'].sum()), 'prop', int(arrays['prop'].sum()),
          '| ready known', int((arrays['ready'] >= 0).sum()), 'not ready', int((arrays['ready'] == 0).sum()),
          'asked while the Flow drove', int(((arrays['ready'] >= 0) & arrays['flow']).sum()), 'refused_local', int(arrays['refused_local'].sum()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('what', choices=('flow', 'arbiter'))
    parser.add_argument('out')
    parser.add_argument('roots', nargs='+')
    parser.add_argument('--old')
    a = parser.parse_args()
    (build_flow if a.what == 'flow' else build_arbiter)(a.out, a.roots, a.old)
