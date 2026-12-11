"""Random-route pedestrian scenes on the DDP benchmark's frame (drive.py --walkers sfmrand).

The DDP evaluator's slot, start and parked cars (16 goal slots x 6 starts, the parked cars of seed 66 + slot number, as
the obstacle benchmark); no props. 2-4 pedestrians (COUNTS), in the scene from the start and standing where they wait
until they set off. Route, pace, size, attention and role are drawn from the scene seed; they walk by the social force
model of ped_sfm.py with avoid_car 0: a car that does not stop for them hits them, a standing car is walked round.

Roles (ROLES): crosser (crosses the car's way), pair (two side by side, 0.7 m apart, crossing together), loiter (stands
in the aisle a few seconds about when the car gets there), dart (hidden between parked cars or deep in an empty slot,
it steps out across the aisle as the car comes within 5-8 m), behind (waits by the next slot and crosses the slot's
mouth behind the car as it reverses in). Some crossers and darts run (RUNNER: children, 2.5-3 m/s); some crossers and
pairs hesitate (HESITANT: a pause before the car's way, half of them a step back).

Every pedestrian bears on the parking: it waits beside the car's way (off the aisle: between parked cars, in an empty
slot, by a car's front) MEET_BEFORE m from where it crosses, walks at most MEET_AFTER m past to END_DEPTH m off the
aisle centre, and sets off from where the car actually is (ped_sfm trigger 'meet': it gets to the crossing as the car
does, MEET_OFF s; a loiterer LOITER_LEAD s before the car) - never on a clock. One whose car never comes (or never
reverses by the slot) stays where it waits.

Nothing makes the parking impossible: the goal slot is closed to the pedestrians and every route ends off the aisle.
Checked without CARLA by tools/sfm_sim.py: a car that stops for them never deadlocks, a car that ignores them hits them.

Seeds: scene seed = SFM_SEED + n + 1,000,000 x K (env SFM_SCENE_SEED=K, default 0).
"""
import math
import os
import random

import numpy as np

import ped_sfm

SFM_SEED = 920000
SCENE_K = int(os.environ.get('SFM_SCENE_SEED', '0') or 0)
AISLE_X = 285.6
ROWS = (298.5, 290.9, 280.0, 272.5)
SLOT_Y = (-235.73, -232.73, -229.53, -226.43, -223.43, -220.23, -217.23, -214.03,
          -210.73, -207.30, -204.23, -201.03, -198.03, -194.90, -191.53, -188.20)
POLES = ((276.3, -234.3), (294.8, -186.4), (294.7, -210.7), (294.7, -234.3), (276.2, -210.7), (276.3, -186.4))
OUTER_X = (266.6, 303.0)
STRIP_X = (276.25, 294.75)
END_Y = (-239.9, -182.5)
CAR_PACE = 1.5          # m/s, the car's pace the timing assumes
CORRIDOR_HALF = 2.0     # m either side of the aisle centre line
GROUPS = (('adult', .7, (1.05, 1.65), .3), ('child', .15, (1.0, 1.4), .25), ('elderly', .15, (.8, 1.1), .3))
ATTENTIVE = .5
COUNTS = ((2, .4), (3, .4), (4, .2))
# what each pedestrian does: crosses the car's way about when the car gets there; steps
# out from between parked cars as the car comes; walks behind the car as it reverses into its slot; stands in the aisle
# a while; two walk side by side
ROLES = (('crosser', .3), ('dart', .25), ('behind', .15), ('loiter', .15), ('pair', .15))
RUNNER = .12                # of crossers and darts: running
RUNNER_PACE = (2.5, 3.0)    # m/s
RUNNER_ACCEL = 2.5          # m/s2
HESITANT = .25              # of crossers and pairs: a pause of 1-2 s before the car's way, half of them a step back
TIMING = 1.5                # s, +- on when a crosser reaches the car's way against a car at CAR_PACE
VIA = .8                    # of crossers: a point on the way in the aisle near the car's way
DART_DIST = (5., 8.)        # m from the car's front to where it steps out, when it sets off
BEHIND_RANGE = (3., 8.)     # m from the reversing car's rear to the slot's mouth, when it sets off
LOITER_S = (3., 8.)         # s stood in the aisle
FALLBACK_T = 60.            # s: one waiting for the car sets off by then anyway
PAIR_GAP = .7               # m between two walking side by side
APPEAR_CLEAR = 3.4      # m from the car's centre: a pedestrian is not set down closer
HIDDEN_X = 232.
NEVER = 1e9                 # start_t of one that sets off only on its trigger
MEET_BEFORE = (2.5, 9.)     # m walked from where it waits to the car's way
MEET_AFTER = 13.            # m at most walked on past the car's way
MEET_OFF = (-.5, .8)        # s: the car gets to the crossing this much after the pedestrian (- before)
LOITER_LEAD = (.5, 2.5)     # s: a loiterer is there this much before the car
WAY_HALF = 1.2              # m either side of the aisle centre: where the car's body passes
OFF_AISLE = 2.4             # m from the aisle centre: off the car's way (beside the parked cars' fronts): where it waits
END_DEPTH = 6.5             # m from the aisle centre where it stops (past the parked cars: the strip, deep in an empty slot): never
                            # left standing where the car swings in


def scene_seed(n):
    return SFM_SEED+n+1000000*SCENE_K


def weighted(rng, items):
    r, acc = rng.random(), 0.
    for item, w in items:
        acc += w
        if r <= acc:
            return item
    return items[-1][0]


class Plan:
    """The pedestrians of one scene, drawn without CARLA: plan(parked boxes, goal) -> list of specs."""

    def __init__(self, slot, ego_start, seed):
        self.slot, self.seed = slot, int(seed)
        self.ego_start = ego_start          # x, y, yaw deg
        self.sign = 1. if math.cos(math.radians(ego_start[2]-90.)) > 0 else -1.     # +1: the car heads +y
        self.slot_xy = (ROWS[slot//16], SLOT_Y[slot % 16])
        self.open_map = None

    def closed_box(self):
        """The goal slot and its mouth (towards the aisle): never walked into."""
        x, y = self.slot_xy
        toward = 1. if AISLE_X > x else -1.
        return (x+toward*.6, y, 0., 6.4, 3.0)

    def in_corridor(self, p):
        x, y = p
        y0, y1 = self.ego_start[1]-2.*self.sign, self.slot_xy[1]+8.*self.sign
        lo, hi = min(y0, y1), max(y0, y1)
        if abs(x-AISLE_X) <= CORRIDOR_HALF and lo <= y <= hi:
            return True
        sx, sy = self.slot_xy        # the slot's mouth: between the slot and the aisle
        return min(sx, AISLE_X) <= x <= max(sx, AISLE_X) and abs(y-sy) <= 2.5

    def starts(self, rng, parked):
        kind = weighted(rng, (('aisle_end', .2), ('outer', .2), ('strip', .2), ('empty_slot', .2), ('car_side', .2)))
        if kind == 'aisle_end':
            return kind, (AISLE_X+rng.uniform(-1.8, 1.8), rng.choice(END_Y))
        if kind == 'outer':
            return kind, (rng.choice(OUTER_X), rng.uniform(-238., -184.))
        if kind == 'strip':
            return kind, (rng.choice(STRIP_X), rng.uniform(-238., -184.))
        if kind == 'empty_slot':
            taken = [(p[0], p[1]) for p in parked]
            free = [(x, y) for x in (ROWS[1], ROWS[2]) for y in SLOT_Y
                    if (x, y) != self.slot_xy and all(math.hypot(x-a, y-b) > 1.5 for a, b in taken)]
            if free:
                return kind, rng.choice(free)
            kind = 'car_side'
        cars = [p for p in parked if abs(p[0]-ROWS[1]) < 1.5 or abs(p[0]-ROWS[2]) < 1.5]
        car = rng.choice(cars)
        edge = AISLE_X-2.3 if car[0] < AISLE_X else AISLE_X+2.3
        return 'car_side', (edge, car[1]+rng.uniform(-1.2, 1.2))

    def ends(self, rng):
        kind = weighted(rng, (('outer', .35), ('strip', .35), ('aisle_end', .3)))
        if kind == 'outer':
            return kind, (rng.choice(OUTER_X), rng.uniform(-238., -184.))
        if kind == 'strip':
            return kind, (rng.choice(STRIP_X), rng.uniform(-238., -184.))
        return kind, (AISLE_X+rng.uniform(-1.5, 1.5), rng.choice(END_Y))

    def exits(self):
        return [(x, y) for x in OUTER_X+STRIP_X for y in (-236., -224., -212., -200., -188.)]

    # ------------------------------------------------------------------ helpers
    def car_time(self, y):
        return 2.+abs(y-self.ego_start[1])/CAR_PACE

    def person(self, rng, runner_ok):
        group = weighted(rng, [((g, lo_hi, r), w) for g, w, lo_hi, r in GROUPS])
        out = dict(group=group[0], pace=rng.uniform(*group[1]), radius=group[2], attentive=rng.random() < ATTENTIVE,
                   accel=None, runner=False)
        if runner_ok and rng.random() < RUNNER:
            child = rng.random() < .6
            out.update(group='child' if child else 'adult', radius=.25 if child else .3, pace=rng.uniform(*RUNNER_PACE),
                       accel=RUNNER_ACCEL, runner=True)
        return out

    @staticmethod
    def route_through(walk_map, legs):
        route = []
        for a, b in zip(legs, legs[1:]):
            leg = walk_map.route(route[-1] if route else a, b)
            if leg is None:
                return None
            route = route+leg[1:] if route else leg
        return Plan.despike(route)

    @staticmethod
    def despike(route, near=.35, loop=.8):
        """Cuts out a stretch that leaves a point and comes back to it (an out-and-back at a point on the way): the walker
        would stand turning on the spot there."""
        out, i = [], 0
        while i < len(route):
            out.append(route[i])
            acc, back = 0., None
            for j in range(i+1, min(len(route), i+60)):
                acc += math.hypot(route[j][0]-route[j-1][0], route[j][1]-route[j-1][1])
                if acc > loop and math.hypot(route[j][0]-route[i][0], route[j][1]-route[i][1]) < near:
                    back = j
            i = back+1 if back is not None else i+1
        return out

    @staticmethod
    def on_to_corner(rng, walk_map, route, end):
        """An aisle-end route goes on along the end lane to the lot's corner, off the car's way."""
        inward = rng.uniform(1., 5.)*(1. if end[1] < -210. else -1.)
        corner = (OUTER_X[0] if end[0] < AISLE_X or rng.random() < .5 else OUTER_X[1], end[1]+inward)
        leg = walk_map.route(route[-1], corner)
        return None if leg is None else route+leg[1:]

    @staticmethod
    def clear_at(walk_map, p, need=.35):
        c = walk_map.cell(p)
        return walk_map.inside(c) and walk_map.clear[c] >= need

    def spec(self, way, who, role, start_t, trigger=None, pauses=(), map_name=None):
        route = way['route']
        return dict(route=[(round(x, 3), round(y, 3)) for x, y in route], pace=round(who['pace'], 3), radius=who['radius'],
                    group=who['group'], attentive=who['attentive'], accel=who['accel'], runner=who['runner'],
                    start_t=round(start_t, 2), start_kind=way['start_kind'], end_kind=way['end_kind'], via=way.get('via'),
                    crosses=bool(way['hits']), length=round(ped_sfm.route_length(route), 1), role=role, trigger=trigger,
                    pauses=list(pauses), map=map_name)

    def crossing_way(self, rng, walk_map, parked, used, ends, via_at=None):
        """A route from a drawn start to a drawn end that crosses the car's way (through via_at if given)."""
        ego = self.ego_start
        lo, hi = sorted((ego[1], self.slot_xy[1]+8.*self.sign))
        for _ in range(80):
            start_kind, start = self.starts(rng, parked)
            end_kind, end = self.ends(rng)
            if math.hypot(start[0]-ego[0], start[1]-ego[1]) < 6. or math.hypot(end[0]-start[0], end[1]-start[1]) < 8.:
                continue
            if any(math.hypot(start[0]-u[0], start[1]-u[1]) < 2. for u in used):
                continue
            if not walk_map.free(start) and walk_map.nearest_free(start, walk_map.clear, 1.) is None:
                continue
            via = via_at
            if via is None and rng.random() < VIA:
                via = (AISLE_X+rng.uniform(-1.8, 1.8), rng.uniform(lo-2., hi+2.))
            route = self.route_through(walk_map, [start]+([via] if via else [])+[end])
            if route is None or len(route) < 10:
                continue
            if end_kind == 'aisle_end':
                route = self.on_to_corner(rng, walk_map, route, end)
                if route is None:
                    continue
            if via_at is not None:
                meet = min(range(len(route)), key=lambda j: math.hypot(route[j][0]-via_at[0], route[j][1]-via_at[1]))
            else:
                on = [j for j, p in enumerate(route) if self.on_way(p)]
                if not on:
                    continue
                meet = min(on, key=lambda j: abs(route[j][0]-AISLE_X))
            if not self.on_way(route[meet], .3 if via_at is not None else 0.):
                continue
            cut = self.trim(rng, walk_map, route, meet)
            if cut is None:
                continue
            route, meet = cut
            if any(math.hypot(route[-1][0]-u[0], route[-1][1]-u[1]) < 2.5 for u in ends):
                continue        # two never end in the same place
            if any(math.hypot(route[0][0]-u[0], route[0][1]-u[1]) < 2. for u in used):
                continue
            if math.hypot(route[0][0]-ego[0], route[0][1]-ego[1]) < 6.:
                continue        # not set down right by the car
            hits = [k for k, p in enumerate(route) if self.in_corridor(p)]
            return dict(route=route, start_kind='beside_way', end_kind='off_way', via=via, hits=hits, meet=meet)
        return None

    def on_way(self, p, extra=0.):
        """On the car's way: the aisle's middle (WAY_HALF), from 3 m past the car's start to 8 m past the slot."""
        ego = self.ego_start
        return (abs(p[0]-AISLE_X) <= WAY_HALF+extra and (p[1]-ego[1])*self.sign >= 3. and
                (self.slot_xy[1]+8.*self.sign-p[1])*self.sign >= 0.)

    def off_way(self, walk_map, p, side=None, depth=OFF_AISLE):
        return (abs(p[0]-AISLE_X) >= depth and (side is None or (p[0]-AISLE_X)*side > 0) and
                self.clear_at(walk_map, p, .3) and not self.in_slot_mouth(p))

    def in_slot_mouth(self, p):
        sx, sy = self.slot_xy
        return min(sx, AISLE_X) <= p[0] <= max(sx, AISLE_X) and abs(p[1]-sy) <= 2.0

    def cut_after(self, walk_map, route, i0, max_len=MEET_AFTER, side=None, min_len=2.5):
        """Index where it stops past route[i0]: the first point min_len.. m on, off the car's way; None past max_len."""
        acc = 0.
        for j in range(i0+1, len(route)):
            acc += math.hypot(route[j][0]-route[j-1][0], route[j][1]-route[j-1][1])
            if acc > max_len:
                return None
            if acc >= min_len and self.off_way(walk_map, route[j], side, END_DEPTH):
                return j
        return None

    def trim(self, rng, walk_map, route, meet):
        """The route cut to where it waits (MEET_BEFORE m before the car's way, off it) .. a little past: (route, meet)."""
        acc, starts = 0., []
        for i in range(meet-1, -1, -1):
            acc += math.hypot(route[i+1][0]-route[i][0], route[i+1][1]-route[i][1])
            if acc > MEET_BEFORE[1]:
                break
            if acc >= MEET_BEFORE[0] and self.off_way(walk_map, route[i]):
                starts.append(i)
        if not starts:
            return None
        i = rng.choice(starts)
        side = 1. if route[i][0] < AISLE_X else -1.         # it ends across the aisle
        j = self.cut_after(walk_map, route, meet, side=side)
        if j is None:
            j = self.cut_after(walk_map, route, meet)
        if j is None:
            return None
        return route[i:j+1], meet-i

    def meet_trigger(self, way, who, pauses, off):
        """Sets off as the car's time to the crossing comes down to its own time there + off."""
        route, m = way['route'], way['meet']
        accel = who['accel'] or ped_sfm.PARAMS['accel']
        own = ped_sfm.route_length(route[:m+1])/who['pace']+who['pace']/(2.*accel)+sum(p['dur'] for p in pauses)
        p = route[m]
        return dict(kind='meet', point=(round(p[0], 3), round(p[1], 3)), lead=round(max(.5, own+off), 2))

    def met(self, way, who, rng):
        """Start time so that it reaches the car's way about when a car at CAR_PACE would (+-TIMING)."""
        route, hits = way['route'], way['hits']
        to_cross = ped_sfm.route_length(route[:hits[0]+1])
        start_t = min(30., max(0., self.car_time(route[hits[0]][1])-to_cross/who['pace']+rng.uniform(-TIMING, TIMING)))
        if self.in_corridor(route[0]):
            start_t = min(start_t, 5.)      # one standing in the car's way does not stand there long
        return start_t

    def hesitation(self, way, rng):
        hits = way['hits']
        if rng.random() >= HESITANT or not hits or hits[0] < 3:
            return []
        return [dict(point=tuple(way['route'][max(1, hits[0]-2)]), dur=round(rng.uniform(1., 2.), 2), kind='hesitating',
                     balk=rng.random() < .5)]

    # ------------------------------------------------------------------ the roles
    def make_crosser(self, rng, walk_map, parked, used, ends):
        way = self.crossing_way(rng, walk_map, parked, used, ends)
        if way is None:
            return None
        who = self.person(rng, True)
        pauses = self.hesitation(way, rng)
        trigger = self.meet_trigger(way, who, pauses, rng.uniform(*MEET_OFF))
        return [self.spec(way, who, 'crosser', NEVER, trigger=trigger, pauses=pauses)]

    def make_loiter(self, rng, walk_map, parked, used, ends):
        """Stands LOITER_S s in the aisle on the car's way (a phone, a boot to load), about when the car gets there."""
        ego, sy = self.ego_start, self.slot_xy[1]
        a, b = ego[1]+5.*self.sign, sy+7.*self.sign      # the car's way: past its start to past the slot (it reverses back)
        if (b-a)*self.sign < 1.:
            return None
        for _ in range(10):
            stand = (AISLE_X+rng.uniform(-WAY_HALF, WAY_HALF), rng.uniform(min(a, b), max(a, b)))
            if abs(stand[1]-sy) < 2.5 or not walk_map.free(stand):      # never in front of the slot's mouth
                continue
            way = self.crossing_way(rng, walk_map, parked, used, ends, via_at=stand)
            if way is None:
                continue
            route, i = way['route'], way['meet']
            if math.hypot(route[i][0]-stand[0], route[i][1]-stand[1]) > .3:
                continue
            who = self.person(rng, False)
            pause = dict(point=tuple(route[i]), dur=round(rng.uniform(*LOITER_S), 2), kind='loitering', balk=False)
            trigger = self.meet_trigger(way, who, [], rng.uniform(*LOITER_LEAD))
            return [self.spec(way, who, 'loiter', NEVER, trigger=trigger, pauses=[pause])]
        return None

    def make_dart(self, rng, walk_map, parked, used, ends):
        """Hidden between two parked cars (or deep in an empty slot behind a parked car on the car's side); steps out
        across the aisle once the car's front is DART_DIST m from where it comes out."""
        taken = [(p[0], p[1]) for p in parked]

        def parked_at(x, y):
            return any(abs(a-x) < 1.5 and abs(b-y) < 1.5 for a, b in taken)
        ego, (gx, gy) = self.ego_start, self.slot_xy
        far = gy+8.*self.sign
        cands = []
        for row_x in (ROWS[1], ROWS[2]):
            toward = 1. if AISLE_X > row_x else -1.
            for k, y in enumerate(SLOT_Y):
                if k+1 < len(SLOT_Y) and parked_at(row_x, y) and parked_at(row_x, SLOT_Y[k+1]):
                    ym = .5*(y+SLOT_Y[k+1])
                    cands.append(('between_cars', (row_x+toward*.4, ym), (row_x+toward*3.2, ym)))
                kn = k-int(self.sign)
                if (row_x, y) != (gx, gy) and not parked_at(row_x, y) and 0 <= kn < len(SLOT_Y) and parked_at(row_x, SLOT_Y[kn]):
                    cands.append(('empty_slot_deep', (row_x-toward*1.0, y), (row_x+toward*3.2, y)))
        ok = []
        for kind, hide, out in cands:
            if (out[1]-ego[1])*self.sign < 2.4+2. or (far-out[1])*self.sign < 0. or abs(out[1]-gy) < 2.5:
                continue
            if any(math.hypot(hide[0]-u[0], hide[1]-u[1]) < 2. for u in used):
                continue
            if not self.clear_at(walk_map, hide) or not walk_map.segment_clear(hide, out, walk_map.clear, need=.35):
                continue
            ok.append((kind, hide, out))
        rng.shuffle(ok)
        for kind, hide, out in ok[:6]:
            side = 1. if out[0] > hide[0] else -1.        # the way it steps out: on across the aisle
            for _ in range(15):
                end_kind, end = self.ends(rng)
                if (end[0]-AISLE_X)*side <= 0.:
                    continue
                rest = walk_map.route(out, end)
                if rest is None:
                    continue
                route = ped_sfm.resample([hide, out], .2)+rest[1:]
                i_out = min(range(len(route)), key=lambda j: math.hypot(route[j][0]-out[0], route[j][1]-out[1]))
                j = self.cut_after(walk_map, route, i_out, max_len=15., side=side)
                if j is None:
                    continue
                route = route[:j+1]
                if any(math.hypot(route[-1][0]-u[0], route[-1][1]-u[1]) < 2.5 for u in ends):
                    continue
                way = dict(route=route, start_kind=kind, end_kind=end_kind, via=None,
                           hits=[k for k, p in enumerate(route) if self.in_corridor(p)])
                who = self.person(rng, True)
                trigger = dict(kind='car_near', point=(round(out[0], 3), round(out[1], 3)),
                               dist=round(rng.uniform(*DART_DIST), 2))
                return [self.spec(way, who, 'dart', NEVER, trigger=trigger)]
        return None

    def make_behind(self, rng, walk_map, parked, used, ends):
        """Waits by the front of a car parked one slot along, then walks across the goal slot's mouth (behind the car)
        once the car reverses with its rear BEHIND_RANGE m from the mouth; never into the slot itself."""
        sx, sy = self.slot_xy
        d = 1. if AISLE_X > sx else -1.
        line_x = sx+d*3.3
        if self.open_map is None:
            boxes = list(walk_map.boxes)
            self.open_map = ped_sfm.WalkMap(boxes, closed=[(sx, sy, 0., 5.0, 2.8)])
        om = self.open_map
        for _ in range(20):
            side = rng.choice((-1., 1.))
            # it waits by the front of the car one slot along (off the car's way), steps out to the mouth's line and
            # crosses it
            a = (sx+d*2.75, sy+side*rng.uniform(3.5, 4.5))
            a2 = (line_x, sy+side*2.2)
            b = (line_x, sy-side*rng.uniform(4.5, 6.))
            if any(math.hypot(a[0]-u[0], a[1]-u[1]) < 2. for u in used):
                continue
            if not self.clear_at(om, a, .3) or not om.segment_clear(a, a2, om.clear, need=.3) or                     not om.segment_clear(a2, b, om.clear, need=.35):
                continue
            end_kind, end = self.ends(rng)
            rest = walk_map.route(b, end)
            if rest is None:
                continue
            route = ped_sfm.resample([a, a2, b], .2)+rest[1:]
            i_b = min(range(len(route)), key=lambda j: math.hypot(route[j][0]-b[0], route[j][1]-b[1]))
            j = self.cut_after(walk_map, route, i_b, max_len=13., min_len=1.)
            if j is None:
                continue
            route = route[:j+1]
            if any(math.hypot(route[-1][0]-u[0], route[-1][1]-u[1]) < 2.5 for u in ends):
                continue
            way = dict(route=route, start_kind='by_slot', end_kind=end_kind, via=None,
                       hits=[k for k, p in enumerate(route) if self.in_corridor(p)])
            who = self.person(rng, False)
            trigger = dict(kind='reversing', point=(round(line_x, 3), round(sy, 3)), lo=0., hi=BEHIND_RANGE[1])
            return [self.spec(way, who, 'behind', NEVER, trigger=trigger, map_name='open')]
        return None

    @staticmethod
    def offset_route(walk_map, route, off):
        out = []
        for i, p in enumerate(route):
            a, b = route[max(i-1, 0)], route[min(i+1, len(route)-1)]
            tx, ty = b[0]-a[0], b[1]-a[1]
            n = math.hypot(tx, ty)
            q = tuple(p)
            if n > 1e-9:
                nx, ny = -ty/n, tx/n
                for f in (1., .6, .3):
                    c = (p[0]+nx*off*f, p[1]+ny*off*f)
                    if Plan.clear_at(walk_map, c, .4):
                        q = c
                        break
            out.append(q)
        if math.hypot(out[0][0]-route[0][0], out[0][1]-route[0][1]) < .6:
            return None
        return ped_sfm.resample(out, .2)

    def make_pair(self, rng, walk_map, parked, used, ends):
        """Two walking side by side PAIR_GAP m apart: a crosser and one beside it (the same pace, start, hesitation)."""
        way = self.crossing_way(rng, walk_map, parked, used, ends)
        if way is None:
            return None
        partner = self.offset_route(walk_map, way['route'], PAIR_GAP*rng.choice((-1., 1.)))
        if partner is None or any(math.hypot(partner[-1][0]-u[0], partner[-1][1]-u[1]) < 1. for u in ends):
            return None
        who = self.person(rng, False)
        other = dict(self.person(rng, False), pace=who['pace'])
        pauses = self.hesitation(way, rng)
        trigger = self.meet_trigger(way, who, pauses, rng.uniform(*MEET_OFF))
        way2 = dict(way, route=partner, hits=[k for k, p in enumerate(partner) if self.in_corridor(p)] or way['hits'])
        pauses2 = []
        for pz in pauses:
            j = min(range(len(partner)), key=lambda i: math.hypot(partner[i][0]-pz['point'][0], partner[i][1]-pz['point'][1]))
            pauses2.append(dict(pz, point=tuple(partner[j])))
        return [self.spec(way, who, 'pair', NEVER, trigger=trigger, pauses=pauses),
                self.spec(way2, other, 'pair', NEVER, trigger=trigger, pauses=pauses2)]

    def plan(self, parked, walk_map=None):
        """parked: boxes (x, y, yaw rad, length, width). Returns (walk_map, [spec dict])."""
        rng = random.Random(self.seed)
        if walk_map is None:
            boxes = [tuple(b) for b in parked]+[(x, y, 0., .4, .4) for x, y in POLES]
            walk_map = ped_sfm.WalkMap(boxes, closed=[self.closed_box()])
        self.open_map = None
        count = weighted(rng, COUNTS)
        specs, used, ends, have = [], [], [], set()
        for _ in range(12):
            if len(specs) >= count:
                break
            role = weighted(rng, ROLES)
            if role == 'pair' and count-len(specs) < 2:
                role = 'crosser'
            if role in ('behind', 'loiter') and role in have:
                role = 'crosser'
            made = getattr(self, 'make_'+role)(rng, walk_map, parked, used, ends)
            if not made:
                continue
            for spec in made:
                spec['name'] = 'ped_{}'.format(len(specs))
                used.append(spec['route'][0])
                ends.append(spec['route'][-1])
                specs.append(spec)
            have.add(role)
        return walk_map, specs


def pedestrian(spec, plan, route=None, heading=None):
    """The ped_sfm.Pedestrian of a spec (route: its route if it was set down further along)."""
    return ped_sfm.Pedestrian(spec['name'], route or spec['route'], spec['pace'], spec['radius'], spec['attentive'],
                              spec['start_t'], heading, trigger=spec.get('trigger'), pauses=spec.get('pauses') or (),
                              accel=spec.get('accel'), walk_map=plan.open_map if spec.get('map') == 'open' else None,
                              role=spec.get('role', 'crosser'))


class _Frame:
    def __init__(self, sign):
        self.v_sign = sign


class SfmScene:
    """drive.py's scene object (as bench_scenes.ObstacleScene): start, corridor_points, spawn, step, futures, walkers,
    events. Set .parked (boxes x, y, yaw rad, length, width) before spawn."""

    prop_count = 0
    prop_sides = None
    kind = case = 'sfm'

    def __init__(self, slot, start, seed, ego_start):
        self.slot, self.seed, self.ego_start = slot, int(seed), ego_start
        self.plan_ = Plan(slot, ego_start, seed)
        self.frame = _Frame(self.plan_.sign)
        self.triggers, self.order, self.events = {}, [], []
        self.walkers, self.specs, self.crowd, self.parked = [], [], None, []

    def start(self, rng):
        return self.ego_start

    def corridor_points(self, spacing=.25):
        return []

    def spawn(self, spawn_fn, blueprints, rng):
        walk_map, self.specs = self.plan_.plan(self.parked)
        peds = []
        for k, spec in enumerate(self.specs):
            full = spec['route']
            bp = rng.choice(blueprints)
            actor, at = None, 0
            for j in range(0, min(len(full)-2, 16)+1, 2):    # its start, else up to 3 m along its route
                heading = math.atan2(full[j+1][1]-full[j][1], full[j+1][0]-full[j][0])
                actor = spawn_fn(bp, full[j], math.degrees(heading))     # in the scene from the start
                if actor is not None:
                    at = j
                    break
            if actor is None:
                return spec['name']
            route = full[at:]
            if at:
                self.events.append(dict(name=spec['name'], event='set_down_along', metres=round(ped_sfm.route_length(full[:at+1]), 2)))
            ped = pedestrian(spec, self.plan_, route, heading)
            peds.append(ped)
            self.walkers.append(dict(actor=actor, id=actor.id, name=spec['name'], scene='sfmrand', position=tuple(route[0]),
                                     velocity=(0., 0.), phase='walking', route=route, goal=route[-1], arrived=False,
                                     navigation_status='waiting', ped=ped, t0=spec['start_t'], stop=1e9, x=route[0][0],
                                     y=route[0][1], vx=0., vy=0., waiting_ticks=0, detour_count=0))
            self.order.append(spec['name'])
            self.triggers[spec['name']] = dict(start_t=spec['start_t'])
        self.crowd = ped_sfm.Crowd(walk_map, peds, exits=self.plan_.exits())
        return None

    def hide(self, w, k):
        import carla
        w['actor'].set_simulate_physics(False)
        w['actor'].set_transform(carla.Transform(carla.Location(x=HIDDEN_X, y=-200.+3.*k, z=.5)))

    def appear(self, w, ego_xy):
        import carla
        ped = w['ped']
        p = ped.route[0]
        if math.hypot(p[0]-ego_xy[0], p[1]-ego_xy[1]) < APPEAR_CLEAR:
            return False
        w['actor'].set_transform(carla.Transform(carla.Location(x=p[0], y=p[1], z=1.0),
                                                 carla.Rotation(yaw=math.degrees(ped.heading))))
        w['actor'].set_simulate_physics(True)
        w['position'] = tuple(p)
        ped.p = tuple(p)
        return True

    def car_state(self, ego):
        t, v, w = ego.get_transform(), ego.get_velocity(), ego.get_angular_velocity()
        yaw = math.radians(t.rotation.yaw)
        box = ego.bounding_box
        # the box's centre in the world (the actor's origin is not the body's centre)
        c = t.transform(box.location)
        return dict(x=c.x, y=c.y, yaw=yaw, length=2*box.extent.x, width=2*box.extent.y,
                    speed=v.x*math.cos(yaw)+v.y*math.sin(yaw), yaw_rate=math.radians(w.z))

    def step(self, t, ego, reversing, dt=1./30):
        import carla
        car = self.car_state(ego)
        for w in self.walkers:
            ped = w['ped']
            loc, vel = w['actor'].get_location(), w['actor'].get_velocity()
            w['position'], w['velocity'] = (loc.x, loc.y), (vel.x, vel.y)
            ped.p = w['position']
            if t >= ped.start_t and not w.get('set_off'):
                w['set_off'] = True
                ped.anchor, ped.anchor_t = ped.p, t
                self.events.append(dict(name=w['name'], t=round(t, 2), ego=[round(car['x'], 2), round(car['y'], 2)]))
        commands = self.crowd.step(t, dt, car)
        for w in self.walkers:
            ped = w['ped']
            heading, speed = commands.get(ped.name, (ped.heading, 0.))
            w['actor'].apply_control(carla.WalkerControl(direction=carla.Vector3D(x=math.cos(heading), y=math.sin(heading), z=0.),
                                                         speed=float(speed), jump=False))
            w['navigation_status'] = ped.status
            if ped.mode == 'done':
                w['arrived'] = True
                w['phase'] = 'standing'
        return [[w['position'][0], w['position'][1], w['velocity'][0], w['velocity'][1]] for w in self.walkers]

    def futures(self, transform, steps=40, dt=.1):
        from scenes import to_local, PEDESTRIAN_HALF_M
        out = []
        for w in self.walkers:
            ped = w['ped']
            position = np.array(w['position'], float)
            points = [position.copy()]
            if ped.mode == 'walking' and not ped.holding:
                route = [np.array(p, float) for p in ped.route[ped.index:]]
                for _ in range(steps):
                    left = ped.pace*dt
                    while route and left > 1e-9:
                        d = np.linalg.norm(route[0]-position)
                        if d <= left:
                            position, left = route[0].copy(), left-d
                            route.pop(0)
                        else:
                            position = position+(route[0]-position)/d*left
                            left = 0.
                    points.append(position.copy())
            else:
                points += [position.copy()]*steps
            local = [to_local(transform, p[0], p[1])[:2] for p in points]
            out.append(dict(positions=[list(p) for p in local], half_length=PEDESTRIAN_HALF_M, half_width=PEDESTRIAN_HALF_M))
        return out

    def record(self):
        """For the episode's meta: the plan and what each pedestrian did."""
        return [dict({k: v for k, v in s.items() if k != 'route'}, route_start=s['route'][0], route_end=s['route'][-1],
                     events=w['ped'].events, status=w['ped'].status)
                for s, w in zip(self.specs, self.walkers)]
