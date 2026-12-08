"""The obstacle benchmark on the DDP evaluation's frame (drive.py --walkers ddpobs).

The DDP evaluator's 96 episodes - 16 goal slots x 6 starts, parked cars of seed 66 + slot number, its Same weather, its goal
box - and in every one of them one obstacle case of six, 16 episodes each:

  along        the ParkingScenes pedestrian (scenes.ParkingScenesWalker: 2 m beside the car's line, 10-30 m back, along
               +y at 1.2 m/s from the first tick) - the one case taken from someone else's benchmark, as it is
  cross        one pedestrian straight across the aisle ahead of the car, set off when the car is 4-6.5 m from its line
  head_on      one pedestrian along the aisle straight at the car, 0.3-0.9 m off the car's line: it walks through where
               the car stands and on, 12 m past the car's start - a car that drives on, stands or backs straight is
               walked into; it has to leave the pedestrian's line
  behind       one pedestrian along the aisle from behind in the car's direction, 0.4-0.9 m off the car's line (the
               car's body reaches 0.93 m, the pedestrian's 0.35 m: they overlap) and on past where the reverse parking
               starts - the car has to leave that line before it stops to park
  prop         one static object (the scene server's props) on the approach, its centre 0.8-1.3 m off the car's
               line: its edge still inside the car's width, the car has to steer round it
  prop_cross   the same and a pedestrian across the aisle past it

and 32 episodes with several pedestrians at once, 16 each, one per goal slot from the slot's head_on start (room
behind to draw back), episode numbers 96..111 and 128..143 (ADDED):

  two_walkers    two pedestrians straight at the car one after the other, on either side of its line (head_on's
                 offsets), at one pace and 8-11 m apart along it all the way: the second sets off once the first has
                 walked that far past the second's start, so the two never come side by side
  multi_walkers  three at once: one straight at the car (head_on's offsets, 12-16 m ahead), one along the side of the
                 aisle towards the car (2.0-2.4 m off its line on the first one's side, 18-24 m ahead; the other side
                 stays free for the way round) and one across the aisle ahead (cross's rule)

Starts. The pedestrian cases start as the DDP evaluator sets the car down: aisle x 285.6, 4.8 or 1.6 m before the slot
(its four near starts), heading towards the slot. The two far starts of every slot (8 m in the DDP evaluator) carry
prop / prop_cross and are moved back to 16 m before the slot on the same line and heading (less where the lot ends
sooner, 10 m at least; where that direction lacks the room, from the other one): a static object needs an approach to
lie on - 3.5 m or more from the car's start and 5 m or more before the slot (scene_server.place_props, the Flow scenes'
rule; scene_server.BENCH_PROP for the place across), never in the slot's mouth nor where the reverse parking swings.

Nothing makes the parking impossible, by construction: the pedestrians never react to the car, walk one straight line
at a constant pace and at its end walk on out of the car's way (scenes.exit_route: along the aisle to the lane past the
slot rows, to the outer lane behind the outer row, along it to the lot's other end, where they stand) - none stands in
the way for good, none leaves the scene (2026-11-30; before, BENCH_EXIT=0, they were taken out at the line's end); a
crossing pedestrian stands in view at the aisle's edge from the start and sets off at its trigger (or once the car
has not come 0.5 m nearer for 3 s), crosses from 1.95 m off the car's line to 1.95 m past it and walks out along that side of the aisle away from the slot
(clear of the longest parked car's front, 0.73 m past the bumper line); one held up by a parked car for 2 s is taken out; a pedestrian coming at the car leaves the side of the aisle away from its line free (head_on, behind:
only where the lot has room behind the car's start to draw back, else the slot's cases change starts); the static
object keeps 2.6 m free beside it (the car's 1.85 m and 0.35 m either side) and the scene server's planner finds a way
round it (detour_route) before
the episode is kept. And by trial: a case that the privileged teacher cannot park (tools/bench_verify.py) is drawn
again with the next seed (data/bench_rerolls.json: episode -> attempt); the table is part of the benchmark. The
several-pedestrian cases follow the same rules but were not driven by the teacher: they are taken as drawn."""
import json
import os
import random

import scenes
from scenes import contract

KINDS = ('along', 'cross', 'head_on', 'behind', 'prop', 'prop_cross')
EPISODES = 96
ADDED = dict(two_walkers=96, multi_walkers=128)     # the several-pedestrian cases: their first episode number, 16 each
ALL = list(range(EPISODES))+[first+k for first in ADDED.values() for k in range(16)]     # the benchmark's 128
NEAR = ('along', 'cross', 'head_on', 'behind')      # the starts 4.8 and 1.6 m before the slot
SEED = 910000
EXIT = os.environ.get('BENCH_EXIT', '1') != '0'      # pedestrians walk out and stay (the benchmark since 2026-11-30)
CROSS_WALK = (3.5, 7.4)     # u a crossing pedestrian stands at, crosses to and walks out along: 1.1 m from the bumper
#                             lines (a 6.27 m car's front reaches 0.73 m past them; a walker is 0.19 m wide each
#                             way), 1.95 m off the aisle centre line
REROLLS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'bench_rerolls.json')
CROSS_ENDS = (3.0, 7.9)     # u: between the bumper lines of the two rows (2.4, 8.5), clear of the parked cars
AISLE = 5.45                # u of the aisle centre line (town04_hardcore_v7.json aisle_u_m)
HEAD_ON_OFF = (.3, .9)      # m off the car's line: the pedestrian walks through the car's place
BEHIND_OFF = (.4, .9)
if os.environ.get('BENCH_WALKER_OFF'):      # a variant (e.g. 0,0.5: straight at the car), not the benchmark's table
    HEAD_ON_OFF = BEHIND_OFF = tuple(float(v) for v in os.environ['BENCH_WALKER_OFF'].split(','))
ROOM_BEHIND = 11.           # m of lot behind the car's start a pedestrian coming at it asks for (the car draws back
#                             about 6 m at an angle to leave the line, its rear 2.4 m behind its centre; with 8.7 m the
#                             teacher was only 0.4 m aside when the lot ended)
NEED = dict(head_on=ROOM_BEHIND, behind=6.5)        # m of lot behind the start a case asks for (behind: where its walker sets off)
PROP_RUN = (16., 10.)       # m before the slot the prop cases start: as far as this, at least this
PROP_BEHIND = 9.            # ... with this much lot behind the start (the rear inside, room to back for the detour)
TWO_GAP = (8., 11.)         # m between the two of two_walkers along the car's line, all the way
SIDE_OFF = (2.0, 2.4)       # m off the car's line: multi_walkers' pedestrian along the side of the aisle
SIDE_LANE = (3.3, 7.6)      # u it keeps within: inside CROSS_ENDS, clear of the parked cars' fronts


def start_v(start):
    """A DDP start along the aisle in the scene frame turned to its heading: -8, -4.8 or -1.6 m (0 abreast of the slot)."""
    return -8.+3.2*(start if start < 3 else 5-start)


def lot_behind(slot, heading):
    """m of lot from abreast of the slot back against the heading (+1: the car heads +y) along the aisle centre line."""
    frame = contract.SceneFrame(scenes.slot_id(slot))
    frame.v_sign = heading
    return -scenes.lot_back(frame, AISLE)


def kinds_of(number):
    """The six starts' cases of slot number 0..15: prop / prop_cross at the far starts 0 and 5, the four pedestrian
    cases turned round the near starts 1..4 - and a pedestrian coming at the car moved to the start of the same
    distance from the other direction where the lot ends too soon behind the first."""
    slot = 16+2*number
    kinds = {0: ('prop', 'prop_cross')[number % 2], 5: ('prop', 'prop_cross')[(number+1) % 2]}
    kinds.update({start: NEAR[(start-1+number) % 4] for start in (1, 2, 3, 4)})
    room = {start: lot_behind(slot, 1 if start < 3 else -1)+start_v(start) for start in (1, 2, 3, 4)}
    for kind in ('head_on', 'behind'):
        start = next(k for k, v in kinds.items() if v == kind)
        other = 5-start
        if room[start] < NEED.get(kind, 0.) and room[other] >= NEED.get(kind, 0.) and room[start] >= NEED.get(kinds[other], 0.):
            kinds[start], kinds[other] = kinds[other], kinds[start]
    return kinds


def case(n):
    """Episode n of ALL: (slot number 0..15, start index 0..5, kind, scenario seed)."""
    if n >= EPISODES:       # a several-pedestrian case: slot number n - first, from that slot's head_on start
        kind, first = next((k, f) for k, f in ADDED.items() if f <= n < f+16)
        number = n-first
        start = next(k for k, v in kinds_of(number).items() if v == 'head_on')
        return number, start, kind, SEED+n
    number, start = (n//6) % 16, n % 6
    attempt = 0
    if os.path.exists(REROLLS):
        with open(REROLLS) as stream:
            attempt = int(json.load(stream).get(str(n), 0))
    return number, start, kinds_of(number)[start], SEED+n+1000*attempt


class ObstacleScene(scenes.NonYieldingWalkers):
    """The pedestrians of one benchmark episode (kinds cross, head_on, behind, prop, prop_cross, two_walkers,
    multi_walkers; `along` is scenes.ParkingScenesWalker) and the car's start. The scene frame's v runs along the car's
    heading."""

    STAY = EXIT

    def __init__(self, slot, start, kind, seed, ego_start):
        scenes.HardcoreWalkers.__init__(self, slot, seed)
        f = self.frame
        f.v_sign = 1 if start < 3 else -1
        rng = random.Random(int(seed)*7+13)
        self.kind, self.case = kind, kind
        self.prop_count = 1 if kind.startswith('prop') else 0
        line = f.local(ego_start[0], ego_start[1])[0]           # u of the car's line (the DDP evaluator's x 285.6)
        if self.prop_count:
            run = min(PROP_RUN[0], lot_behind(slot, f.v_sign)-PROP_BEHIND)
            if run < PROP_RUN[1]:           # the lot ends too soon behind: from the other direction
                f.v_sign = -f.v_sign
                run = min(PROP_RUN[0], lot_behind(slot, f.v_sign)-PROP_BEHIND)
            s0 = -run
            ego_start = (ego_start[0], f.world(line, s0)[1], 90. if f.v_sign > 0 else -90.)
        else:
            s0 = start_v(start)
        self.ego_start, self.start_v = ego_start, s0
        self.back = scenes.lot_back(f, AISLE)
        f.v_sign = -f.v_sign
        self.front = -scenes.lot_back(f, AISLE)
        f.v_sign = -f.v_sign
        self.kinds, self.paths, self.triggers, self.order, self.paces, self.plan, self.leads = [], {}, {}, [], {}, {}, {}
        side = rng.choice((-1., 1.))
        walkers = []
        if kind == 'multi_walkers':
            end = max(s0-12., self.back+.5)
            u = line+side*rng.uniform(*HEAD_ON_OFF)
            v0 = min(s0+rng.uniform(12., 16.), self.front-1.)
            walkers.append(('front_0', [(u, v0), (u, end)], dict(kind='at_once'), rng.uniform(1., 1.4)))
            us = min(max(line+side*rng.uniform(*SIDE_OFF), SIDE_LANE[0]), SIDE_LANE[1])
            vs = min(s0+rng.uniform(18., 24.), self.front-1.)
            walkers.append(('side_1', [(us, vs), (us, end)], dict(kind='at_once'), rng.uniform(1., 1.4)))
            v = min(rng.uniform(max(s0+5., -2.), min(s0+10., 9.)), self.front-2.)
            cside = rng.choice((-1., 1.))
            trigger = dict(kind='v_at_least', v=v-rng.uniform(4., 6.5), stall_s=3., stall_after_s=5.)
            there = CROSS_WALK if cside > 0 else CROSS_WALK[::-1]
            walkers.append(('cross_2', [(there[0], v), (there[1], v)], trigger, rng.uniform(1., 1.5)))
        elif kind == 'two_walkers':
            # one pace for both; the second is set down at its start (the first's start + gap, the lot's front edge
            # at most) and sets off once the first has walked gap past that start ('gap' trigger, step): the two
            # come gap apart all the way, never side by side (one each side of the car's line: no way past)
            end = max(s0-12., self.back+.5)
            pace, gap = rng.uniform(1., 1.4), rng.uniform(*TWO_GAP)
            first = min(s0+rng.uniform(11., 14.), self.front-1.)
            second = min(first+gap, self.front-1.)
            for i, (v0, sgn) in enumerate(((first, side), (second, -side))):
                u = line+sgn*rng.uniform(*HEAD_ON_OFF)
                trigger = dict(kind='at_once') if i == 0 else dict(kind='gap', name='front_0', gap=gap)
                walkers.append(('front_{}'.format(i), [(u, v0), (u, end)], trigger, pace))
        if kind in ('cross', 'prop_cross'):
            # ahead of the car, past the static object if there is one; never beyond the lot's end
            lo, hi = (-3., 6.) if kind == 'prop_cross' else (max(s0+5., -2.), min(s0+10., 9.))
            v = min(rng.uniform(lo, hi), self.front-2.)
            ends = CROSS_ENDS if side > 0 else CROSS_ENDS[::-1]
            trigger = dict(kind='v_at_least', v=v-rng.uniform(4., 6.5))
            pace = rng.uniform(1., 1.5)
            if EXIT:
                # standing at the edge from the start, setting off at the trigger or once the car has stood 1.5 s
                # (after leaving its start, or 5 s into the episode): a car waiting for the standing pedestrian
                # would wait for good
                # ... or once the car has not come 0.5 m nearer for 3 s (5 s into the episode at the earliest),
                # standing or going to and fro: a pedestrian does not wait for good for a car that does not come
                trigger.update(stall_s=3., stall_after_s=5.)
                there = CROSS_WALK if ends[1] > ends[0] else CROSS_WALK[::-1]
                walkers.append(('cross_0', [(there[0], v), (there[1], v)], trigger, pace))
            else:
                walkers.append(('cross_0', [(ends[0], v), (ends[1], v)], trigger, pace))
        elif kind == 'head_on':
            u = line+side*rng.uniform(*HEAD_ON_OFF)
            v0 = min(s0+rng.uniform(12., 16.), self.front-1.)
            walkers.append(('front_0', [(u, v0), (u, max(s0-12., self.back+.5))], dict(kind='at_once'), rng.uniform(1., 1.4)))
        elif kind == 'behind':
            u = line+side*rng.uniform(*BEHIND_OFF)
            v0 = max(s0-rng.uniform(6., 10.), self.back+.5)
            walkers.append(('behind_0', [(u, v0), (u, min(14., self.front-1.))], dict(kind='at_once'), rng.uniform(1.2, 1.5)))
        for name, route, trigger, pace in walkers:
            self.kinds.append(name.rsplit('_', 1)[0])
            self.paths[name] = [f.world(*p) for p in route]
            if EXIT:        # on out of the car's way: along the aisle away from the slot (crossing: from where it
                #             crossed to), then scenes.exit_route
                if name.startswith('cross'):
                    away = 1. if route[-1][1] >= 0. else -1.
                    a, b = f.world(route[-1][0], route[-1][1]), f.world(route[-1][0], route[-1][1]+away)
                    dy = 1. if b[1] > a[1] else -1.
                else:
                    dy = 1. if self.paths[name][-1][1] > self.paths[name][0][1] else -1.
                    # a start past the end lane, on the walkway beyond the kerb, moves to the lane: from there a
                    # walker cannot step onto the lot and is taken out held up (head_on of n3, n51 before)
                    x0, y0 = self.paths[name][0]
                    self.paths[name][0] = (x0, min(max(y0, scenes.EXIT_END_Y[0]), scenes.EXIT_END_Y[1]))
                    self.paths[name] = scenes.trim_to_end_lane(self.paths[name], dy)
                end = self.paths[name][-1]
                self.paths[name] = self.paths[name]+scenes.exit_route(end[0], end[1], dy)
            if trigger['kind'] == 'gap':     # from the start it really has (moved onto the end lane, above)
                trigger = dict(trigger, v=f.local(*self.paths[name][0])[1]-trigger['gap'])
            self.plan[name], self.paces[name] = trigger, pace
            self.order.append(name)
            self.triggers[name] = dict(center_uv=[AISLE, s0], radius_m=0.)      # for the meta only

    def start(self, rng):
        return self.ego_start

    def corridor_points(self, spacing=.25):
        return []           # the DDP evaluator's parked cars stay as they are

    def spawn(self, spawn_fn, blueprints, rng):
        """As NonYieldingWalkers.spawn, but a crossing pedestrian stays in view where it stands (EXIT)."""
        failed = scenes.HardcoreWalkers.spawn(self, spawn_fn, blueprints, rng)
        if failed is None:
            for w in self.walkers:
                if not (EXIT and w['name'].startswith('cross')):
                    self.hide(w)
        return failed

    def step(self, t, ego, reversing):
        # 'gap' (two_walkers): a walker sets off once the one it follows has walked to plan['v'] (its gap past this
        # one's start) or is out of the scene
        for w in self.walkers:
            plan = self.plan.get(w['name'])
            if w['phase'] == 'waiting' and plan and plan['kind'] == 'gap':
                lead = next(o for o in self.walkers if o['name'] == plan['name'])
                if lead['phase'] == 'cleared' or (lead['phase'] in ('walking', 'standing')
                                                  and self.frame.local(*lead['position'])[1] <= plan['v']):
                    self.plan[w['name']] = dict(plan, kind='at_once')
        return scenes.NonYieldingWalkers.step(self, t, ego, reversing)

    def appear(self, w, ego_xy):
        if EXIT and w['name'].startswith('cross'):
            return True         # standing at its route's start since the episode began: it sets off from there
        return scenes.NonYieldingWalkers.appear(self, w, ego_xy)


def make(slot, start, kind, seed, ego_start):
    if kind == 'along':
        scene = scenes.ParkingScenesWalker(ego_start, seed, exit=EXIT)
        scene.prop_count, scene.kind = 0, kind
        return scene
    return ObstacleScene(slot, start, kind, seed, ego_start)


if __name__ == '__main__':
    import collections
    table = [case(n) for n in ALL]
    print(collections.Counter(k for _, _, k, _ in table))
    print(sorted(collections.Counter((k, s) for _, s, k, _ in table).items()))
