"""Random-route pedestrian scenes on the DDP benchmark's frame (drive.py --walkers sfmrand).

The DDP evaluator's slot, start and parked cars (16 goal slots x 6 starts, the parked cars of seed 66 + slot number, as
the obstacle benchmark); no props. The pedestrians are in the scene from the start, standing where they wait until
they set off; who they are, where they go, their pace and when they set off are drawn from the scene seed. They walk by
the social force model of ped_sfm.py (the interaction law of Moussaid et al. 2009) with avoid_car 0: a car that neither
stops for them nor goes round them hits them.

A scene (Plan.plan) is drawn in four groups, 4-8 pedestrians in all (one for whom no place is found is left out):
  - 1-2 walking along the aisle near the car's way, blind to the car while it drives along the aisle (DETOURS; ped_sfm
    Pedestrian.blind): one coming towards it (oncoming, at most one in a scene; it sets off so that it meets the car
    DETOUR_MEET m or more past the car's start) or one walking ahead of it the same way, slowly (ahead). They keep to
    one side of the aisle centre (DETOUR_OFF m, all on the same side in a scene) so that the other side stays free for
    the car, come onto that line from the aisle's end or from beside the parked cars and leave it along the end lane or
    between the parked cars. A car that only stops is walked into; a car that goes round them parks.
  - 1-2 on their own errands (MILLS, role 'mill'): standing in view beside the aisle, each sets off at MILL_START s to
    a place MILL_STEP m away anywhere along the aisle (MILL_OFF of them beside the parked cars' fronts) on a leg that
    passes through the car's working area, and then walks out to an exit away from the car; it never comes back.
  - 1-2 of the roles of OTHER_ROLES: crosser (crosses the car's way about when the car gets there), dart (hidden between
    parked cars or deep in an empty slot, it steps out across the aisle as the car comes within 5-8 m), behind (waits
    by the next slot and crosses the slot's mouth behind the car as it reverses in). Some crossers and darts run
    (RUNNER: children, 2.5-3 m/s). They wait beside the car's way MEET_BEFORE m from where they cross and set off from
    where the car actually is (ped_sfm trigger 'meet') - never on a clock.
  - 1-2 more on their own errands (EXTRA_MILLS), drawn last.
No one stands still in the aisle and no two walk side by side (the roles loiter and pair are not drawn; HESITANT 0).

Nothing makes the parking impossible: the goal slot is closed to the pedestrians, every route ends off the aisle or
leaves the lot, and the walkers along the aisle leave its other side free. Checked without CARLA by tools/sfm_sim.py,
which replays recorded drives as a car that stops for anyone in its way (yieldrule), one that swerves round the blind
walkers (swerve) and one that ignores everyone (replay).

Seeds: scene seed = SFM_SEED + n + 1,000,000 x K (env SFM_SCENE_SEED=K, default 0). Start pose perturbation
(start_jitter.py) moves only the car: spawn uses the plan made from the DDP start when drive.py has set .planned.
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
DESIRED_SPEED = (1.29, .19)     # m/s, mean and sd (Moussaid et al. 2009); GROUPS' speed ranges unused
COUNTS = ((2, .4), (3, .4), (4, .2))
# the roles of the earlier random-route set: crosses the car's way about when the car gets there; steps
# out from between parked cars as the car comes; walks behind the car as it reverses into its slot; stands in the aisle
# a while; two walk side by side (loiter and pair are not drawn: OTHER_ROLES)
ROLES = (('crosser', .3), ('dart', .25), ('behind', .15), ('loiter', .15), ('pair', .15))
RUNNER = .12                # of crossers and darts: running
RUNNER_PACE = (2.5, 3.0)    # m/s
RUNNER_ACCEL = 2.5          # m/s2
HESITANT = 0.               # (no one stops on the way) of crossers and pairs: a pause of 1-2 s before the car's way, half of them a step back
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
# Pedestrians on their own errands (role 'mill'; MILL_ERRAND): standing in view beside the aisle, one sets off at
# MILL_START s to a place MILL_STEP m away anywhere along the aisle - the leg passing through the car's working area,
# the aisle (MILL_BAND m either side of its centre) from MILL_BEHIND m behind the car's start to MILL_PAST m past
# the slot, never the slot or its mouth - and then (MILL_S 0) walks out to an exit away from the car. It does not
# yield to a moving car (nor walk into its side); it walks round a standing one. The other MILL_* settings (milling
# round the car, standing) are off.
MILLS = ((1, .6), (2, .4))
OTHERS = ((1, .6), (2, .4))
OTHER_ROLES = tuple(r for r in ROLES if r[0] not in ('loiter', 'pair'))   # no one stands in the aisle,
# no pairs: everyone walks on their own
MILL_BAND = 2.3             # m either side of the aisle centre
MILL_PAST = 12.             # m past the slot along the car's way
MILL_STEP = (12., 30.)      # m from where it is to the next place
MILL_ERRAND = True          # places anywhere along the aisle (not near the car, not ahead of it), each
                            # leg passing through the car's working area
MILL_OFF = .3                # of the legs: to a place beside the parked cars' fronts (to one's car), not the aisle
MILL_NEAR = 10.             # m at most from the car's centre to the next place
MILL_CLEAR = 1.2            # m at least from the car's body to the next place
MILL_PAUSE = (0., 0.)       # s stood at a place (none: it keeps walking)
MILL_LONG = 0.              # of the places: a long stand (none: it never stands)
MILL_LONG_PAUSE = (8., 25.)
MILL_STAND_OFF = .8         # m off the aisle centre at least, for a long stand (the other side: 3.2 m free or more)
MILL_AHEAD = 0.             # of the places: ahead of the car along its motion (its heading when it stands), 1-9 m past its
                            # front (or rear, backing), within 2.5 m of its line
MILL_BEHIND = 8.            # m behind the car's start the working area begins
MILL_PASSAGE = 3.2          # m: a long stand leaves the aisle this wide free beside it and the other pedestrians near
                            # (where they are and where a milling one is going; the aisle taken as 2.7 m either side)
AISLE_FREE_HALF = 2.7
MILL_START = (.5, 3.)       # s: it sets off then (it stands in view at its start until)
MILL_S = (0., 0.)           # s milling after setting off: none - one leg, then out to an exit away from the car
                            # (ped_sfm mill_step 'leaving'); it never comes back
EXTRA_MILLS = ((1, .5), (2, .5))   # walkers on one errand added after all the others (drawn last from the
                            # scene's rng)
# Pedestrians the car can only miss by going round them (DETOUR_SET): every scene has 1-2 walking along the aisle
# near the car's way (DETOURS), blind to the car while it drives along the aisle (ped_sfm Pedestrian.blind): one
# coming towards it (oncoming, at most one in a scene: sets off to meet the car DETOUR_MEET m or more from its
# start; past it on to the lot's end lane or between the parked cars and out) or one walking ahead of it the same
# way, slowly (ahead). They keep to one side of the aisle centre (DETOUR_OFF m), all on the same side in a scene,
# so that the other side is free for the car (>= 3.2 m). A car that only stops is walked into; a car that goes
# round them parks.
DETOUR_SET = True
DETOURS = ((1, .6), (2, .4))
DETOUR_KINDS = (('oncoming', .7), ('ahead', .3))
DETOUR_OFF = (.3, 1.1)      # m from the aisle centre (the car's way: WAY_HALF 1.2 either side)
DETOUR_MEET = 5.            # m past the car's start at least where an oncoming one meets the car
DETOUR_RUN = (8., 16.)      # m an oncoming one walks before the meeting
DETOUR_OFFSET_T = (-.3, .8) # s: the car gets to the meeting this much after it
AHEAD_START = (7., 13.)     # m ahead of the car's start (centre) where one walking ahead starts
AHEAD_PACE = (.6, .95)      # m/s
AHEAD_SET_OFF = (.3, 1.5)   # s
BLIND_COS = math.cos(math.radians(40.))
if DETOUR_SET:      # beside them: 1-2 on their own errands, 1-2 other roles, then 1-2 more on errands
    DETOURS = ((1, .65), (2, .35))
    MILLS = ((1, .6), (2, .4))
    OTHERS = ((1, .7), (2, .3))


def scene_seed(n):
    return SFM_SEED+n+1000000*SCENE_K


def weighted(rng, items):
    r, acc = rng.random()*sum(w for _, w in items), 0.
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
        # desired speed: Moussaid et al. 2009, N(1.29, 0.19) m/s, kept within 0.7-1.9 (group: size only)
        pace = min(1.9, max(.7, rng.gauss(*DESIRED_SPEED)))
        out = dict(group=group[0], pace=pace, radius=group[2], attentive=rng.random() < ATTENTIVE,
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

    # ------------------------------------------------------------------ milling (the persistent set)
    def mill_span(self):
        """The car's working area along the aisle, as u (m along the car's heading from its start): lo, hi."""
        return -MILL_BEHIND, (self.slot_xy[1]-self.ego_start[1])*self.sign+MILL_PAST

    def mill_sampler(self, walk_map):
        lo_u, hi_u = self.mill_span()
        ego = self.ego_start

        def passage(p, others):
            """The widest free stretch across the aisle at p with a pedestrian there and the others within 3 m along."""
            taken = [(p[0]-.35, p[0]+.35)]
            for o in others:
                for q in [o.p]+([tuple(o.route[-1])] if o.mill is not None else []):
                    if abs(q[1]-p[1]) < 3.:
                        taken.append((q[0]-.35, q[0]+.35))
            edge, best = AISLE_X-AISLE_FREE_HALF, 0.
            for a, b in sorted(taken):
                best, edge = max(best, a-edge), max(edge, b)
            return max(best, AISLE_X+AISLE_FREE_HALF-edge)

        def sample(rng, ped, car, others=()):
            if car is None:         # (planning: the car at its start)
                car = dict(x=ego[0], y=ego[1], yaw=math.radians(ego[2]), length=4.79, width=2.16)
            box = (car['x'], car['y'], car['yaw'], car['length'], car['width'])
            long = rng.random() < MILL_LONG
            ahead = rng.random() < MILL_AHEAD
            d = -1. if car.get('speed', 0.) < -.05 else 1.
            c, s = math.cos(car['yaw']), math.sin(car['yaw'])
            for i in range(80):
                if i == 50:
                    ahead = False       # (no place ahead: anywhere near)
                if MILL_ERRAND:
                    y = rng.uniform(END_Y[0]+1.5, END_Y[1]-1.5)
                    # its own errand, but this aisle: the leg (from where it is to there) runs through the working area
                    ua, ub = sorted(((ped.p[1]-ego[1])*self.sign, (y-ego[1])*self.sign))
                    if ub < lo_u+2. or ua > hi_u-2.:
                        continue
                    off = (rng.uniform(2.4, 3.3)*rng.choice((-1., 1.)) if rng.random() < MILL_OFF
                           else rng.uniform(-MILL_BAND, MILL_BAND))
                else:
                    y = ego[1]+rng.uniform(lo_u, hi_u)*self.sign
                    if not END_Y[0]+1.5 <= y <= END_Y[1]-1.5:
                        continue
                    off = rng.uniform(MILL_STAND_OFF, MILL_BAND)*rng.choice((-1., 1.)) if long else rng.uniform(-MILL_BAND, MILL_BAND)
                p = (AISLE_X+off, y)
                if not MILL_STEP[0] <= math.hypot(p[0]-ped.p[0], p[1]-ped.p[1]) <= MILL_STEP[1]:
                    continue
                if (not MILL_ERRAND and math.hypot(p[0]-car['x'], p[1]-car['y']) > MILL_NEAR) or \
                        ped_sfm.point_gap(p[0], p[1], box)[0] < MILL_CLEAR:
                    continue
                if self.in_slot_mouth(p) or not self.clear_at(walk_map, p, .35):
                    continue
                if long and passage(p, others) < MILL_PASSAGE:
                    continue
                if ahead:
                    along = d*((p[0]-car['x'])*c+(p[1]-car['y'])*s)-car['length']/2.
                    if not 1. <= along <= 9. or abs(-(p[0]-car['x'])*s+(p[1]-car['y'])*c) > 2.5:
                        continue
                return p, long
            return None, False
        return sample

    def detour_line(self, walk_map, legs, a, b):
        """A route through legs whose stretch from a to b (along the aisle) keeps to that line; None if it strays."""
        route = self.route_through(walk_map, legs)
        if route is None or len(route) < 4:
            return None
        dx, dy = b[0]-a[0], b[1]-a[1]
        L = math.hypot(dx, dy)
        for x, y in route:
            s = ((x-a[0])*dx+(y-a[1])*dy)/L
            if 1. < s < L-1. and abs(-(x-a[0])*dy+(y-a[1])*dx)/L > .45:
                return None             # (round something: not the line along the aisle)
        straight = sum(math.hypot(q[0]-p[0], q[1]-p[1]) for p, q in zip(legs, legs[1:]))
        if ped_sfm.route_length(route) > 1.6*straight+4.:
            return None                 # (a long way round to its way out)
        return route

    def make_detour(self, rng, walk_map, parked, used, ends, side, kind):
        """kind oncoming / ahead: on some stretch of its way it walks along the aisle side*DETOUR_OFF m off its centre
        (the line drifting a little), blind to the car; it comes onto that line from the aisle's end or from beside the
        parked cars (either side) and leaves it along the end lane or between the parked cars."""
        ego = self.ego_start
        u_slot = (self.slot_xy[1]-ego[1])*self.sign
        u_near = (END_Y[0] if self.sign > 0 else END_Y[1])-ego[1]
        u_far = (END_Y[1] if self.sign > 0 else END_Y[0])-ego[1]
        u_near, u_far = u_near*self.sign, u_far*self.sign
        at = lambda u: ego[1]+u*self.sign       # noqa: E731
        for i in range(80):
            xa, xb = (AISLE_X+side*rng.uniform(*DETOUR_OFF) for _ in range(2))
            who = self.person(rng, False)
            if kind == 'oncoming':
                u_meet = rng.uniform(DETOUR_MEET, max(DETOUR_MEET+1., u_slot-2.))
                u0 = min(u_meet+rng.uniform(*DETOUR_RUN), u_far-1.2)
                if u0-u_meet < 5.:
                    continue
                walk = -1.                       # its u goes down (towards the car's start)
                gap_out = rng.random() < .5 and u_meet-5. > u_near+3.
                u1 = rng.uniform(u_near+3., u_meet-5.) if gap_out else u_near+1.
                start_t, trig_u = NEVER, u_meet
            else:
                u0 = rng.uniform(*AHEAD_START)
                walk = 1.
                gap_out = rng.random() < .5 and u_slot+4. < u_far-3.
                u1 = rng.uniform(u_slot+4., min(u_slot+12., u_far-3.)) if gap_out else min(u_slot+rng.uniform(6., 12.), u_far-1.2)
                if u1-u0 < 8.:
                    continue
                who.update(pace=rng.uniform(*AHEAD_PACE), group='elderly' if rng.random() < .5 else 'adult')
                start_t, trig_u = rng.uniform(*AHEAD_SET_OFF), None
            a, b = (xa, at(u0)), (xb, at(u1))
            if rng.random() < .5:       # out from beside the parked cars (its car, a gap), onto its line
                pre_u = u0-walk*rng.uniform(1.5, 4.)
                if not u_near+1. < pre_u < u_far-1.:
                    continue
                start = (AISLE_X+rng.choice((-1., 1.))*rng.uniform(2.4, 3.1), at(pre_u))
                legs, start_kind = [start, a], 'beside_way'
            else:
                start, legs, start_kind = a, [a], 'aisle'
            if gap_out:                 # off between the parked cars (to the strip or the outer lane)
                out = (AISLE_X+rng.choice((-1., 1.))*rng.uniform(6.5, 9.), at(u1+walk*rng.uniform(0., 2.)))
                end_kind = 'between_cars'
            else:                       # along the end lane, off to the side
                out = (AISLE_X+rng.choice((-1., 1.))*rng.uniform(6.5, 9.), b[1])
                end_kind = 'lane'
            legs += [b, out]
            if any(math.hypot(start[0]-u[0], start[1]-u[1]) < 2. for u in used):
                continue
            if not self.clear_at(walk_map, start, .3) or self.in_slot_mouth(start) or \
                    math.hypot(start[0]-ego[0], start[1]-ego[1]) < 5.:
                continue
            route = self.detour_line(walk_map, legs, a, b)
            if route is None:
                continue
            way = dict(route=route, start_kind=start_kind, end_kind=end_kind, via=None,
                       hits=[k for k, p in enumerate(route) if self.in_corridor(p)])
            trigger = None
            if trig_u is not None:
                f = (u0-trig_u)/(u0-u1)
                p = (a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f)
                way['meet'] = min(range(len(route)), key=lambda k: math.hypot(route[k][0]-p[0], route[k][1]-p[1]))
                trigger = self.meet_trigger(way, who, [], rng.uniform(*DETOUR_OFFSET_T))
            spec = self.spec(way, who, kind, start_t, trigger=trigger)
            spec['blind'] = True
            return [spec]
        return None

    def make_mill(self, rng, walk_map, parked, used, ends):
        """Stands in view beside the aisle (2-3.5 m off its centre, within the working area), sets off at MILL_START and
        mills (ped_sfm Pedestrian.mill) - its spec's route is its first leg."""
        ego = self.ego_start
        lo_u, hi_u = self.mill_span()
        sample = self.mill_sampler(walk_map)
        for i in range(120):
            side = rng.choice((-1., 1.))
            y = ego[1]+rng.uniform(lo_u, hi_u)*self.sign
            start = (AISLE_X+side*rng.uniform(2., 3.5) if i < 80 else AISLE_X+side*rng.uniform(1.6, 2.3), y)
            if not END_Y[0]+1.5 <= y <= END_Y[1]-1.5 or math.hypot(start[0]-ego[0], start[1]-ego[1]) < 5.:
                continue
            if self.in_slot_mouth(start) or not self.clear_at(walk_map, start, .3):
                continue
            if any(math.hypot(start[0]-u[0], start[1]-u[1]) < 2. for u in used):
                continue

            class _At:
                p = start
            target, long = sample(rng, _At, None)
            if target is None:
                continue
            route = walk_map.route(start, target)
            if route is None or len(route) < 3:
                continue
            who = self.person(rng, False)
            start_t = rng.uniform(*MILL_START)
            way = dict(route=route, start_kind='beside_way', end_kind='milling', via=None,
                       hits=[k for k, p in enumerate(route) if self.in_corridor(p)])
            spec = self.spec(way, who, 'mill', start_t)
            spec.update(mill_until=round(start_t+rng.uniform(*MILL_S), 2), mill_seed=rng.randrange(1 << 30),
                        mill_long=long)
            return [spec]
        return None

    def plan(self, parked, walk_map=None):
        """parked: boxes (x, y, yaw rad, length, width). Returns (walk_map, [spec dict])."""
        rng = random.Random(self.seed)
        if walk_map is None:
            boxes = [tuple(b) for b in parked]+[(x, y, 0., .4, .4) for x, y in POLES]
            walk_map = ped_sfm.WalkMap(boxes, closed=[self.closed_box()])
        self.open_map = None
        self.walk_map = walk_map
        specs, used, ends, have = [], [], [], set()
        if DETOUR_SET:
            side, want = rng.choice((-1., 1.)), weighted(rng, DETOURS)
            for _ in range(6):
                if len(specs) >= want:
                    break
                kind = weighted(rng, DETOUR_KINDS)
                if kind == 'oncoming' and any(x['role'] == 'oncoming' for x in specs):
                    kind = 'ahead'      # one coming towards the car at most
                made = self.make_detour(rng, walk_map, parked, used, ends, side, kind)
                if made:
                    for spec in made:
                        spec['name'] = 'ped_{}'.format(len(specs))
                        used.append(spec['route'][0])
                        specs.append(spec)
        base = len(specs)
        mills = base+weighted(rng, MILLS)
        for _ in range(8):
            if len(specs) >= mills:
                break
            made = self.make_mill(rng, walk_map, parked, used, ends)
            if made:
                for spec in made:
                    spec['name'] = 'ped_{}'.format(len(specs))
                    used.append(spec['route'][0])
                    specs.append(spec)
        count = len(specs)+weighted(rng, OTHERS)
        for _ in range(12):
            if len(specs) >= count:
                break
            role = weighted(rng, OTHER_ROLES)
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
        extra = len(specs)+weighted(rng, EXTRA_MILLS)
        for _ in range(8):
            if len(specs) >= extra:
                break
            made = self.make_mill(rng, walk_map, parked, used, ends)
            if made:
                for spec in made:
                    spec['name'] = 'ped_{}'.format(len(specs))
                    used.append(spec['route'][0])
                    specs.append(spec)
        return walk_map, specs


def pedestrian(spec, plan, route=None, heading=None):
    """The ped_sfm.Pedestrian of a spec (route: its route if it was set down further along)."""
    ped = ped_sfm.Pedestrian(spec['name'], route or spec['route'], spec['pace'], spec['radius'], spec['attentive'],
                             spec['start_t'], heading, trigger=spec.get('trigger'), pauses=spec.get('pauses') or (),
                             accel=spec.get('accel'), walk_map=plan.open_map if spec.get('map') == 'open' else None,
                             role=spec.get('role', 'crosser'))
    if spec.get('blind'):
        ped.blind = dict(axis=math.pi/2., cos=BLIND_COS)
    if spec.get('role') == 'mill':
        ped.mill = dict(until=spec['mill_until'], rng=random.Random(spec['mill_seed']), sample=plan.mill_sampler(plan.walk_map),
                        pause=MILL_PAUSE, long_pause=MILL_LONG_PAUSE, next_long=spec.get('mill_long', False), errand=MILL_ERRAND)
    return ped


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
        walk_map, self.specs = getattr(self, 'planned', None) or self.plan_.plan(self.parked)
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
