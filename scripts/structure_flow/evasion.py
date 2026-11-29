"""The long look of the safety check: which of the avoidance Flow's candidates is driven.

safety.safe() looks 1.3 s ahead (the chunk and its braking). A walker that does not yield reaches a car that stands
still too: the car has to be out of the way before. So every candidate is also judged by the best outcome it leaves
open over HORIZON steps - the chunk followed by any of CONTINUATIONS, which are assumed here and never driven - against
the people going on at their velocity and the static mask of the perceived BEV. choose():
  1. the first candidate that passes safety.safe() and leaves an outcome that keeps KEEP from the people;
  2. else, where standing still is not safe either, the candidate that leaves the best outcome, if better than standing;
  3. else the first candidate that passes safety.safe(), else stand.
Nothing but the Flow's candidates (or standing) is ever driven.
"""
import numpy as np

import safety

HORIZON = 40                    # steps of 0.1 s
STRIDE = 2                      # poses checked against mask and people every 0.2 s
CONTINUATIONS = ('brake', 'hold', 'straighten', 'counter', 'resume', 'pass_left', 'pass_right', 'aside_left',
                 'aside_right', 'aside_back_left', 'aside_back_right')
KEEP, GAIN = .35, .15           # m from the people a plan should keep; m better than standing to be worth it
CAP = 1.                        # m: farther than this from everybody all plans are alike
CHUNK = safety.CHUNK_STEPS
_U, _V = np.meshgrid(np.linspace(-safety.HALF_LENGTH, safety.HALF_LENGTH, 33),
                     np.linspace(-safety.HALF_WIDTH, safety.HALF_WIDTH, 15))
BODY = np.stack((_U.ravel(), _V.ravel()), 1)      # 0.15 m apart
BODY_EDGE = np.minimum(safety.HALF_LENGTH-np.abs(BODY[:, 0]), safety.HALF_WIDTH-np.abs(BODY[:, 1]))+.1


def commands(actions, gears):
    """safety.commands() for every chunk and continuation: gear, speed, steer [N, K, HORIZON]."""
    n, k = len(actions), len(CONTINUATIONS)
    index = np.minimum(np.arange(HORIZON)//2, 3)
    gear = np.broadcast_to(gears[:, None, index], (n, k, HORIZON)).copy()
    speed = np.broadcast_to(actions[:, None, index, 1], (n, k, HORIZON)).copy()
    steer = np.broadcast_to(actions[:, None, index, 0], (n, k, HORIZON)).copy()
    mean = actions[:, :, 0].mean(1)
    tail = np.arange(HORIZON-CHUNK)
    for j, name in enumerate(CONTINUATIONS):
        g, v, w = gear[:, j, CHUNK:], speed[:, j, CHUNK:], steer[:, j, CHUNK:]
        if name == 'brake':
            g[:], v[:] = 1, 0.
        elif name == 'straighten':
            w[:] = 0.
        elif name == 'counter':
            w[:] = np.where(tail[None] < CHUNK, -mean[:, None], 0.)
        elif name == 'resume':
            g[:], v[:], w[:] = 0, safety.PASS_SPEED, 0.
        elif name.startswith('aside'):
            side = -1. if name.endswith('left') else 1.
            on = tail < safety.ASIDE_STEPS
            g[:], v[:] = np.where(on, 2 if '_back_' in name else 0, 1), np.where(on, safety.ASIDE_SPEED, 0.)
            w[:] = np.where(on, side*safety.ASIDE_STEER, 0.)
        elif name.startswith('pass'):
            side = -1. if name == 'pass_left' else 1.
            p = safety.PASS_STEPS
            g[:], v[:] = 0, safety.PASS_SPEED
            w[:] = np.where(tail < p, side*safety.PASS_STEER, np.where(tail < 2*p, -side*safety.PASS_STEER, 0.))
    return gear, speed, steer


def rollouts(actions, gears, state):
    """safety.rollout() in one batch: poses [N, K, HORIZON, 3] (x, y, yaw) of every chunk and continuation."""
    gear, fraction, wanted = (a.reshape(-1, HORIZON) for a in commands(np.asarray(actions, float), np.asarray(gears, int)))
    n = len(gear)
    dt = safety.DT
    x, y, yaw = np.zeros(n), np.zeros(n), np.zeros(n)
    steer = np.full(n, float(state.get('base_steer_normalized', 0.)))
    speed = np.full(n, abs(float(state.get('speed_kmh', 0.)))/3.6)
    direction = np.full(n, 1 if int(state.get('control_direction', 1)) > 0 else -1)
    hold = np.full(n, max(0., float(state.get('gear_hold_remaining_s', 0.))))
    settle = np.full(n, max(0., float(state.get('gear_shift_settle_remaining_s', 0.))))
    confirm = max(0., float(state.get('gear_request_confirm_s', .2)))
    minimum, settling = max(0., float(state.get('gear_min_hold_s', .7))), max(0., float(state.get('gear_shift_settle_s', .1)))
    wait = np.zeros(n)
    poses = np.zeros((n, HORIZON, 3))
    for k in range(HORIZON):
        requested = np.where(gear[:, k] == 0, 1, np.where(gear[:, k] == 2, -1, 0))
        desired = fraction[:, k]*np.where(gear[:, k] == 0, 12./3.6, 10./3.6)
        braking = (requested == 0) | (requested != direction) | (settle > 0.)
        asking = (requested != 0) & (requested != direction) & (speed <= .25/3.6) & (hold <= 0.) & (settle <= 0.)
        same = ~asking & ((requested == direction) | (requested == 0))
        wait = np.where(asking, wait+dt, np.where(same, 0., wait))
        change = asking & (wait >= confirm-1e-8)
        direction = np.where(change, requested, direction)
        wait = np.where(change, 0., wait)
        hold, settle = np.where(change, minimum, hold), np.where(change, settling, settle)
        old = speed
        speed = np.where(braking, np.maximum(0., speed-4.*dt),
                         np.maximum(0., speed+np.clip(desired-speed, -4.*dt, 2.*dt)))
        steer = steer+np.clip(wanted[:, k]-steer, -2.*dt, 2.*dt)
        ds = direction*(old+speed)*.5*dt
        turn = ds*np.tan(steer*safety.MAX_STEER_RAD)/safety.WHEELBASE_M
        middle = yaw+turn/2.
        chord = ds*np.sinc(turn/2./np.pi)           # the arc's chord: exact for constant curvature
        x, y, yaw = x+chord*np.cos(middle), y+chord*np.sin(middle), yaw+turn
        poses[:, k] = np.stack((x, y, yaw), 1)
        hold, settle = np.maximum(0., hold-dt), np.maximum(0., settle-dt)
    return poses.reshape(len(actions), len(CONTINUATIONS), HORIZON, 3)


def static_depth(mask200, poses):
    """How deep occupied cells reach into the body box at the poses [P, 3], m, 0.1 m at least (0: free)."""
    mask = np.asarray(mask200, bool)
    if not mask.any():
        return np.zeros(len(poses))
    poses = poses.astype(np.float32)
    body = BODY.astype(np.float32)
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    row = np.floor((10.-(poses[:, 0:1]+c*body[:, 0]-s*body[:, 1]))*10.).astype(np.int32)
    col = np.floor((poses[:, 1:2]+s*body[:, 0]+c*body[:, 1]+10.)*10.).astype(np.int32)
    inside = (row >= 0) & (row < 200) & (col >= 0) & (col < 200)
    hit = inside & mask[np.clip(row, 0, 199), np.clip(col, 0, 199)]
    return np.where(hit, BODY_EDGE[None], 0.).max(1)


def people_gaps(poses, people):
    """Gap between the body and the nearest person at the poses [N, K, T, 3], STRIDE steps apart: [N, K, T], m
    (99 without people)."""
    n, k, steps = poses.shape[:3]
    if not people:
        return np.full((n, k, steps), 99.)
    at = np.arange(1, steps+1)*STRIDE
    xy = np.stack([np.asarray(p['positions'], float)[np.minimum(at, len(p['positions'])-1)] for p in people], 1)
    dx, dy = xy[None, None, :, :, 0]-poses[..., 0:1], xy[None, None, :, :, 1]-poses[..., 1:2]
    c, s = np.cos(poses[..., 2:3]), np.sin(poses[..., 2:3])
    u, v = np.abs(c*dx+s*dy)-2.4, np.abs(-s*dx+c*dy)-1.08          # the bounding box of the car itself
    outside = np.hypot(np.maximum(u, 0.), np.maximum(v, 0.))
    return (outside+np.minimum(np.maximum(u, v), 0.)-safety.WALKER_RADIUS).min(3)


def outcomes(actions, gears, state, mask200, people):
    """Per chunk: the best min gap to the people over the horizon among its continuations that stay off the static
    mask (capped at CAP; -9 where none does) [N], and the continuation it came with."""
    poses = rollouts(actions, gears, state)[:, :, STRIDE-1::STRIDE]
    n, k, steps = poses.shape[:3]
    start = float(static_depth(mask200, np.zeros((1, 3)))[0])
    depth = static_depth(mask200, poses.reshape(-1, 3)).reshape(n, k, steps)
    free = depth.max(2) <= start+safety.ESCAPE_SLACK
    gaps = np.where(free, np.minimum(people_gaps(poses, people).min(2), CAP), -9.)
    return gaps.max(1), gaps.argmax(1)


def choose(candidates, state, mask200, people):
    """The chunk to drive: (candidate dict or None to stand, how: 'flow', 'evade', 'short', 'stand', details)."""
    if not people:
        for c in candidates:
            if safety.safe(c['actions'], c['gears'], state, mask200, people):
                return c, 'flow', {}
        return None, 'stand', {}
    still = np.zeros((1, 4, 2))
    still[0, :, 0] = float(state.get('base_steer_normalized', 0.))
    actions = np.concatenate((np.stack([c['actions'] for c in candidates]).astype(float), still))
    gears = np.concatenate((np.stack([c['gears'] for c in candidates]).astype(int), np.ones((1, 4), int)))
    best, _ = outcomes(actions, gears, state, mask200, people)
    # standing here: what a car that just stays gets, not one that stands 0.8 s and then pulls away
    stay = rollouts(still, np.ones((1, 4), int), state)[:, :1, STRIDE-1::STRIDE]
    stand = float(min(CAP, people_gaps(stay, people).min()))
    short = None
    for n, c in enumerate(candidates):
        if not safety.safe(c['actions'], c['gears'], state, mask200, people):
            continue
        short = c if short is None else short
        if best[n] >= KEEP:
            return c, 'flow', dict(stand=stand, gap=float(best[n]))
    if stand < KEEP:
        # standing is not safe either: the candidate whose way out keeps most from the people
        n = int(best[:len(candidates)].argmax())
        if best[n] > stand+GAIN:
            return candidates[n], 'evade', dict(stand=stand, gap=float(best[n]))
    elif short is None:
        return None, 'stand', dict(stand=stand)
    return (short, 'short', dict(stand=stand)) if short is not None else (None, 'stand', dict(stand=stand))
