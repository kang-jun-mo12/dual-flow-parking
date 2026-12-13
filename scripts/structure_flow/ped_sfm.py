"""Social-force pedestrians for the random-route pedestrian benchmark (drive.py --walkers sfmrand, sfm_scene.py).

Model. The pedestrian interaction law of Moussaid, Helbing, Garnier, Johansson, Combe and Theraulaz (2009, Proc. R. Soc.
B 276, 2755-2762), in a headed update. A pedestrian relaxes towards its desired velocity with the time TAU; from each
other pedestrian j it feels, with D = lambda (v_i - v_j) + e_ij (e_ij the unit vector from i to j), t = D / |D|, n its
normal, B = gamma |D|, d the distance of the centres and theta the angle from t to e_ij (+ eps B: a bias to the right),
    f_ij = -A exp(-d / B) [exp(-(n' B theta)^2) t + sign(theta) exp(-(n B theta)^2) n]       (Eqs. 4-6)
a slowing part along t and a turning part along n; from parked cars and lamp posts a wall force a exp(-d / b) along
their normal, d measured from the pedestrian's edge (the wall law of the paper, after Johansson et al. 2007). The
paper's values (tau 0.54 s, A 4.5 m/s2, gamma 0.35, n 2, n' 3, lambda 2, a 3 m/s2, b 0.1 m) are in PARAMS; the desired
speeds (N(1.29, 0.19) m/s) are drawn in sfm_scene. The forces are applied in a headed form (after the headed social
force model of Farina et al. 2017; ours, not the paper's): the pedestrian has a heading and a forward speed >= 0, the
force along the heading changes the speed (bounded by accel and brake_force), its direction turns the heading (bounded
turn rate). Pushed from the front a pedestrian slows, stops and turns - it never walks backwards or slides sideways.

Routes. A pedestrian walks a route found on a grid of the lot (A*, kept clear of parked cars and lamp posts, the goal
slot closed, paths kept away from the cars where there is room), string-pulled and smoothed, by a carrot ahead on it.

The car (avoid_car 0, the default and the benchmark's setting). A pedestrian does not yield to, stop short of or step
aside from a MOVING car, and the car pushes no one: a car that does not stop for a pedestrian hits it. A STANDING car
(slower than car_standing) is walked round - the route found again with the car as an obstacle - and never walked
into, so car and pedestrian never wait for each other. Two kinds of pedestrian go further:
  - blind (Pedestrian.blind): while the car drives along the aisle (not backing, its heading within acos(cos) of the
    aisle) it walks on as if the car were not there - no going round a standing car, no stopping short of its body: it
    walks into a car that only stops. Once the car turns into its slot or backs it is as any other.
  - on an errand (Pedestrian.mill with errand): it walks to its place without standing still (it keeps walking through
    its turns) and then out to an exit away from the car (mill_step); held up, it goes round as any other; it keeps out
    of the moving car's body where the car is now (it does not walk into the car's side), not out of where the car is
    going. (Milling without an errand - place to place round the car, heading elsewhere when held up - is not used by
    the benchmark.)
avoid_car 1 adds a behaviour layer for a gentler crowd: an attentive pedestrian yields to a moving car that would reach
its way within yield_horizon s, every pedestrian stops short of the car's stopping zone (reaction time stop_react plus
braking at stop_decel), steps aside from a slow car (closing speed <= evade_speed_max), and a standing car repels.

Among themselves: two pedestrians held up face to face (a narrow gap): after MAKE_WAY_AFTER s the one later in the list
steps aside and goes round; one held up by a pedestrian standing still goes round it. A hard check: a pedestrian never
walks faster than it can stop (HARD_BRAKE) before a pedestrian ahead (and before the car's body when the car stands,
or always with avoid_car 1).

Setting off. A pedestrian stands where it waits until its trigger (Pedestrian.trigger): 'meet' (it sets off so that it
gets to a point on the car's way as the car does: the car's distance to the point along its motion over its speed is
within lead s; not while the point is behind the car or more than 4 m to its side), 'car_near' (the moving car's front,
or rear when backing, within dist of a point) or 'reversing' (the car backing with its rear lo..hi m from a point).
One the car stands by for 3 s sets off anyway. On the way: pauses and balking (a step back after hesitating), its own
acceleration (a running child), its own walk map (one walking across the slot's mouth); given up on its way, it walks
to the nearest exit away from the car.

Nothing makes the parking impossible: the goal slot is never walked into, every route ends off the aisle (the outer
lanes and the strips between back-to-back rows, where the car never drives) or leaves the lot.

Pure Python + numpy (Python 3.7, numpy 1.18), no CARLA.
"""
import heapq
import math
import random

import numpy as np

PARAMS = dict(
    # social force coefficients: Moussaid, Helbing, Garnier, Johansson, Combe, Theraulaz 2009, Proc. R. Soc. B 276,
    # 2755-2762 - relaxation time, the pedestrian interaction law (Eqs. 4-6, the side bias), the wall force (as there,
    # after Johansson et al. 2007); desired speeds N(1.29, 0.19) m/s in sfm_scene
    tau=.54,                # s, relaxation towards the desired velocity (Moussaid 2009: 0.54 +- 0.05)
    m_a=4.5,                # m/s2, interaction strength A (4.5 +- 0.3)
    m_gamma=.35,            # interaction range B = gamma |D| (0.35 +- 0.01)
    m_n=2.,                 # angular range of the turning part n (2.0 +- 0.1)
    m_n2=3.,                # angular range of the slowing part n' (3.0 +- 0.7)
    m_lambda=2.,            # weight of the relative velocity in the interaction direction (2.0 +- 0.2)
    m_eps=.005,             # side bias (theta + eps B: > 0 the right-hand side)
    wall_a=3., wall_b=.1,   # m/s2, m: wall force a exp(-d/b), d from the body's edge (ours: the edge, not the centre)
    # (ours, not the paper's: the headed update below - acceleration and braking bounds, turn rates, route carrot)
    accel=2.5,              # m/s2, most forward acceleration (above tau's 1.29/0.54 = 2.4: does not bind)
    brake=2.0,              # m/s2, braking of the rules (standing still, yielding)
    brake_force=4.5,        # m/s2, most braking from the forces (the interaction law's A)
    turn_gain=3.0,          # 1/s, heading -> desired heading
    turn_max=2.0,           # rad/s, most turn rate while walking
    turn_max_slow=3.5,      # rad/s, ... below SLOW
    slow=.3,                # m/s
    turn_lead=.6,           # s, the force bends the heading this far ahead
    radius=.3,              # m, body radius (child .25)
    lam=.3,                 # anisotropy: weight of what lies behind
    ped_a=2.0, ped_b=.35, ped_range=8.,         # (ped_a, ped_b: the earlier law, unused) m within which others count
    obs_a=1.5, obs_b=.2, obs_range=1.2,         # (obs_a, obs_b unused) m within which parked cars, posts count
    car_a=3.0, car_b=.4, car_range=2.5,         # the ego car
    force_max=10.,          # m/s2, the social forces' sum (a numerical guard only)
    carrot_min=1.0, carrot_max=2.0,             # m ahead on the route
    yield_horizon=2.,       # s of the car's motion swept
    yield_margin=.6,        # m round the car's swept body
    yield_look=6.,          # m of route ahead checked
    yield_gap=.5,           # s: the car must get there this much after the pedestrian for it to go first
    stop_react=.4,          # s: the car's reaction ...
    stop_decel=4.,          # ... and braking (m/s2): no one steps into where the car could no longer stop short of
    evade_speed_max=1.,     # m/s: only a car creeping at it (closing no faster) is stepped away from; a faster one hits
    balk_s=1.2,             # s of stepping back after a hesitation
    yield_stand=.6,         # m before the swept area it stands
    yield_max=5.,           # s, longest yield at once; then IMPATIENT s of not yielding
    impatient=3.,
    car_standing=.25,       # m/s: below, the car stands
    make_way_after=1.5,     # s held up face to face by another pedestrian: the one later in the list steps aside ...
    make_way_s=1.2,         # ... for this long, then routes round the other
    evade_gap=.6,           # m: a car coming at it nearer than this (+ EVADE_LEAD s of its closing speed) ...
    evade_lead=1.,          # ... and it steps out of the way
    detour_margin=.5,       # m round a standing car's body: its route goes round
    detour_every=1.5,       # s between route searches round the car
    hard_brake=3.,          # m/s2: it walks no faster than it can stop at this before the car's body ...
    hard_car=.15,           # ... + this, m
    avoid_car=0,            # 1: yields to / stops short of / steps aside from a moving car, a standing car pushes
    emergency=5.,           # m/s2, the hardest braking at all
    hard_ped=.05,
    stuck_s=2.5,            # s commanded on but moved less than STUCK_M: route again / give up
    stuck_m=.15,
    arrive=.35,             # m
)
CELL = .25
HARD_CLEAR = .45            # m from a static obstacle's surface a route keeps (radius .3 + .15)
SOFT_CLEAR = 1.2            # m: closer than this costs more (routes keep to the middle of a gap where they can)
SOFT_COST = 2.5
WALK_BOUNDS = (266., 303.5, -240.3, -182.2)     # x0, x1, y0, y1: the lot inside its kerbs (outer and end lanes)


def wrap(a):
    return (a+math.pi) % (2*math.pi)-math.pi


def box_gap(px, py, box):
    """Distance from points (arrays) to an oriented box (x, y, yaw rad, length, width) surface, 0 inside; and the unit
    normal pointing out (world axes)."""
    x, y, yaw, length, width = box
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px-x, py-y
    lx, ly = c*dx+s*dy, -s*dx+c*dy
    ox, oy = np.maximum(np.abs(lx)-length/2., 0.), np.maximum(np.abs(ly)-width/2., 0.)
    gap = np.hypot(ox, oy)
    with np.errstate(invalid='ignore', divide='ignore'):
        nx = np.where(gap > 1e-9, np.sign(lx)*ox/np.maximum(gap, 1e-9), 0.)
        ny = np.where(gap > 1e-9, np.sign(ly)*oy/np.maximum(gap, 1e-9), 0.)
    return gap, (c*nx-s*ny, s*nx+c*ny)


def point_gap(px, py, box):
    """Scalar box_gap for one point: (gap, (nx, ny)); inside: (0, the direction out of the nearest side)."""
    x, y, yaw, length, width = box
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px-x, py-y
    lx, ly = c*dx+s*dy, -s*dx+c*dy
    hx, hy = length/2., width/2.
    ox, oy = max(abs(lx)-hx, 0.), max(abs(ly)-hy, 0.)
    gap = math.hypot(ox, oy)
    if gap > 1e-9:
        nx, ny = math.copysign(ox/gap, lx), math.copysign(oy/gap, ly)
    elif hx-abs(lx) < hy-abs(ly):
        gap, nx, ny = 0., math.copysign(1., lx), 0.
    else:
        gap, nx, ny = 0., 0., math.copysign(1., ly)
    return gap, (c*nx-s*ny, s*nx+c*ny)


class WalkMap:
    """The lot's walkable grid: clearance (m) of every cell to the static obstacles (parked cars, posts, closed
    boxes). Routes by A* on it."""

    def __init__(self, boxes, closed=(), bounds=WALK_BOUNDS):
        self.boxes = [tuple(float(v) for v in b) for b in boxes]
        self.closed = [tuple(float(v) for v in b) for b in closed]
        self.x0, x1, self.y0, y1 = bounds
        self.nx, self.ny = int(round((x1-self.x0)/CELL))+1, int(round((y1-self.y0)/CELL))+1
        xs, ys = self.x0+np.arange(self.nx)*CELL, self.y0+np.arange(self.ny)*CELL
        self.X, self.Y = np.meshgrid(xs, ys, indexing='ij')
        self.clear = self.clearance(self.boxes+self.closed)

    def clearance(self, boxes):
        clear = np.full(self.X.shape, 99.)
        for b in boxes:
            clear = np.minimum(clear, box_gap(self.X, self.Y, b)[0])
        return clear

    def cell(self, p):
        return (int(round((p[0]-self.x0)/CELL)), int(round((p[1]-self.y0)/CELL)))

    def point(self, c):
        return (self.x0+c[0]*CELL, self.y0+c[1]*CELL)

    def inside(self, c):
        return 0 <= c[0] < self.nx and 0 <= c[1] < self.ny

    def free(self, p, clear=None, extra=()):
        c = self.cell(p)
        if not self.inside(c):
            return False
        g = self.clear[c] if clear is None else clear[c]
        for b in extra:
            g = min(g, point_gap(p[0], p[1], b)[0])
        return g >= HARD_CLEAR

    def nearest_free(self, p, clear, reach=2.5):
        """The free cell nearest p within reach (m), or None."""
        c0 = self.cell(p)
        best, r = None, int(reach/CELL)
        for dx in range(-r, r+1):
            for dy in range(-r, r+1):
                c = (c0[0]+dx, c0[1]+dy)
                if self.inside(c) and clear[c] >= HARD_CLEAR:
                    d = dx*dx+dy*dy
                    if best is None or d < best[0]:
                        best = (d, c)
        return None if best is None else best[1]

    def route(self, start, goal, extra=()):
        """A smoothed route of points 0.2 m apart from start to goal clear of the obstacles (and the extra boxes),
        or None."""
        clear = self.clear if not extra else np.minimum(self.clear, self.clearance(list(extra)))
        a, b = self.nearest_free(start, clear), self.nearest_free(goal, clear)
        if a is None or b is None:
            return None
        cost = 1.+SOFT_COST*np.clip((SOFT_CLEAR-clear)/(SOFT_CLEAR-HARD_CLEAR), 0., 1.)
        blocked = clear < HARD_CLEAR
        g = {a: 0.}
        parent = {}
        heap = [(math.hypot(b[0]-a[0], b[1]-a[1]), a)]
        done = set()
        steps = ((1, 0, 1.), (-1, 0, 1.), (0, 1, 1.), (0, -1, 1.), (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142),
                 (-1, -1, 1.4142))
        while heap:
            _, c = heapq.heappop(heap)
            if c == b:
                break
            if c in done:
                continue
            done.add(c)
            for dx, dy, w in steps:
                n = (c[0]+dx, c[1]+dy)
                if not self.inside(n) or blocked[n] or n in done:
                    continue
                if dx and dy and (blocked[c[0]+dx, c[1]] or blocked[c[0], c[1]+dy]):
                    continue
                d = g[c]+w*.5*(cost[c]+cost[n])
                if d < g.get(n, 1e18):
                    g[n] = d
                    parent[n] = c
                    heapq.heappush(heap, (d+math.hypot(b[0]-n[0], b[1]-n[1]), n))
        if b not in g:
            return None
        cells = [b]
        while cells[-1] != a:
            cells.append(parent[cells[-1]])
        points = [self.point(c) for c in reversed(cells)]
        points[0], points[-1] = (tuple(start) if self.free(start, clear) else points[0]), (tuple(goal) if self.free(goal, clear) else points[-1])
        return self.smooth(points, clear)

    def segment_clear(self, p, q, clear, need=HARD_CLEAR):
        n = max(2, int(math.hypot(q[0]-p[0], q[1]-p[1])/(CELL*.5)))
        for i in range(n+1):
            t = i/float(n)
            c = self.cell((p[0]+(q[0]-p[0])*t, p[1]+(q[1]-p[1])*t))
            if not self.inside(c) or clear[c] < need:
                return False
        return True

    def smooth(self, points, clear):
        # string pulling where the straight line keeps the soft clearance (or the grid path's own), then two Chaikin
        # passes kept only where they stay clear, then points 0.2 m apart
        out, i = [points[0]], 0
        while i < len(points)-1:
            j = len(points)-1
            while j > i+1 and not self.segment_clear(points[i], points[j], clear,
                                                     min(SOFT_CLEAR*.75, clear[self.cell(points[i])], clear[self.cell(points[j])])):
                j -= 1
            out.append(points[j])
            i = j
        for _ in range(3):
            if len(out) < 3:
                break
            new = [out[0]]
            for p, q in zip(out, out[1:]):
                new += [(.75*p[0]+.25*q[0], .75*p[1]+.25*q[1]), (.25*p[0]+.75*q[0], .25*p[1]+.75*q[1])]
            new.append(out[-1])
            if all(clear[self.cell(p)] >= HARD_CLEAR for p in new) and all(
                    self.segment_clear(p, q, clear) for p, q in zip(new, new[1:])):
                out = new
            else:
                break
        return resample(out, .2)


def resample(points, step):
    out = [tuple(points[0])]
    left = 0.
    for p, q in zip(points, points[1:]):
        d = math.hypot(q[0]-p[0], q[1]-p[1])
        t = step-left
        while t <= d:
            out.append((p[0]+(q[0]-p[0])*t/d, p[1]+(q[1]-p[1])*t/d))
            t += step
        left = d-(t-step)
    if math.hypot(out[-1][0]-points[-1][0], out[-1][1]-points[-1][1]) > 1e-6:
        out.append(tuple(points[-1]))
    return out


def route_length(route):
    return sum(math.hypot(q[0]-p[0], q[1]-p[1]) for p, q in zip(route, route[1:]))


def car_sweep(car, horizon, step=.25):
    """The car's boxes over the next `horizon` s at constant signed speed and yaw rate: [(t, box)]."""
    x, y, yaw = car['x'], car['y'], car['yaw']
    v, w = car['speed'], car.get('yaw_rate', 0.)
    out = [(0., (x, y, yaw, car['length'], car['width']))]
    t = 0.
    while t < horizon-1e-9:
        t += step
        yaw_mid = yaw+.5*w*step
        x, y, yaw = x+v*step*math.cos(yaw_mid), y+v*step*math.sin(yaw_mid), yaw+w*step
        out.append((t, (x, y, yaw, car['length'], car['width'])))
    return out


class Pedestrian:
    def __init__(self, name, route, pace, radius=.3, attentive=True, start_t=0., heading=None, rng=None, trigger=None,
                 pauses=(), accel=None, walk_map=None, role='crosser'):
        self.name, self.route, self.pace, self.radius, self.attentive = name, list(route), pace, radius, attentive
        self.start_t = start_t
        # trigger: None (sets off at start_t) or a dict - kind 'car_near' (sets off once the car's front, coming or
        # standing, is within dist m of point: one stepping out from between parked cars) or 'reversing' (once the car
        # backs with its rear lo..hi m from point: one walking behind a car reversing into its slot); start_t is then
        # the latest it sets off anyway
        self.trigger = trigger
        # pauses: [dict(point, dur, kind 'loitering'|'hesitating', balk)]: on reaching point it stands dur s (balk:
        # then steps back BALK_S s before it goes on)
        self.pauses = [dict(p, done=False) for p in pauses]
        self.pause, self.balk = None, None
        self.accel = accel              # m/s2, its own most acceleration (a runner); None: PARAMS accel
        self.walk_map = walk_map        # its own grid for routing again (one allowed across the goal slot's mouth)
        self.role = role
        self.holding = True
        self.car_wait = None
        self.round_ok = True
        self.p = tuple(route[0])
        self.heading = heading if heading is not None else math.atan2(route[1][1]-route[0][1], route[1][0]-route[0][0])
        self.speed = 0.
        self.index = 0              # route point the walker has reached
        self.mode = 'walking'       # walking (standing at its start until start_t) / done
        self.status = 'waiting'
        self.yield_since = None
        self.impatient_until = -1.
        self.next_detour = -1.
        self.detoured = False
        self.anchor, self.anchor_t = self.p, 0.
        self.stuck = 0
        self.rng = rng or random.Random(0)
        self.events = []
        self.blocker = None         # what held it back last tick (None, 'car', a Pedestrian)
        self.blocked_since = None
        self.make_way = None        # (until t, direction) while it steps aside for another pedestrian
        # mill: None, or a dict - until (t it stops and walks out to an exit), rng, sample(rng, ped, car) -> (point,
        # long) the next place to walk to, pause (lo, hi) s at a place, long_pause (lo, hi) s at a place drawn as long,
        # errand (places anywhere along the aisle, not near the car); it walks place to place until then
        self.mill = None
        # blind: None, or dict(axis rad, cos) - while the car drives along that axis (not
        # backing, its heading within acos(cos) of it) it walks on as if the car were not there: no going round a
        # standing car, no stopping short of its body (it walks into a car that only stops); once the car turns into
        # its slot or backs it is as any other
        self.blind = None

    def velocity(self):
        return (self.speed*math.cos(self.heading), self.speed*math.sin(self.heading))


class Crowd:
    """The pedestrians of one episode: step(t, dt, car, positions) -> per pedestrian (heading rad, speed m/s), the
    command to walk with (forward along the heading)."""

    def __init__(self, walk_map, pedestrians, exits=(), params=None):
        self.map, self.peds, self.exits = walk_map, list(pedestrians), list(exits)
        self.k = dict(PARAMS, **(params or {}))

    def can_appear(self, ped, car, clear_car=3.4, clear_ped=1.2):
        """Whether ped may be set down at its route's start now: not within clear_car m of the car's centre, nor within
        clear_ped m of another pedestrian in the scene."""
        p = ped.route[0]
        if car is not None and math.hypot(p[0]-car['x'], p[1]-car['y']) < clear_car:
            return False
        return all(o is ped or o.mode == 'waiting' or math.hypot(o.p[0]-p[0], o.p[1]-p[1]) >= clear_ped for o in self.peds)

    # ------------------------------------------------------------------ route following
    def progress(self, ped):
        """Advance ped.index to the route point nearest the walker (searching ahead only)."""
        r, p = ped.route, ped.p
        best, bi = 1e9, ped.index
        for i in range(ped.index, min(len(r), ped.index+30)):
            d = (r[i][0]-p[0])**2+(r[i][1]-p[1])**2
            if d < best:
                best, bi = d, i
        ped.index = bi
        return math.sqrt(best)

    def carrot(self, ped):
        k = self.k
        ahead = min(k['carrot_max'], max(k['carrot_min'], .8+.6*ped.speed))
        r, left, i = ped.route, ahead, ped.index
        while i < len(r)-1:
            d = math.hypot(r[i+1][0]-r[i][0], r[i+1][1]-r[i][1])
            if d >= left:
                t = left/max(d, 1e-9)
                return (r[i][0]+(r[i+1][0]-r[i][0])*t, r[i][1]+(r[i+1][1]-r[i][1])*t)
            left -= d
            i += 1
        return r[-1]

    def left_on_route(self, ped):
        r = ped.route
        return math.hypot(r[ped.index][0]-ped.p[0], r[ped.index][1]-ped.p[1])+route_length(r[ped.index:])

    # ------------------------------------------------------------------ the car
    def conflict(self, ped, car, sweep):
        """Distance along the route ahead (m) to where the car's swept body (with margin) first covers it and whether
        the car gets there first; (None, False) without one."""
        k = self.k
        r = ped.route
        travelled = math.hypot(r[ped.index][0]-ped.p[0], r[ped.index][1]-ped.p[1])
        i = ped.index
        pace = max(ped.pace, .5)
        while i < len(r) and travelled <= k['yield_look']:
            for t, box in sweep:
                if point_gap(r[i][0], r[i][1], box)[0] < k['yield_margin']+ped.radius:
                    first = t < travelled/pace+k['yield_gap']
                    return travelled, first
            if i+1 < len(r):
                travelled += math.hypot(r[i+1][0]-r[i][0], r[i+1][1]-r[i][1])
            i += 1
        return None, False

    def map_of(self, ped):
        return ped.walk_map or self.map

    def triggered(self, ped, car):
        """Whether the car sets ped (holding at its start for a trigger) off now."""
        trig = ped.trigger
        c, s = math.cos(car['yaw']), math.sin(car['yaw'])
        half = car['length']/2.
        px, py = trig['point']
        if trig['kind'] == 'car_near':       # (not a standing car: it steps out only as the car comes on)
            back = car['speed'] < -.05
            fx, fy = car['x']+(-1. if back else 1.)*c*half, car['y']+(-1. if back else 1.)*s*half
            dx, dy = px-fx, py-fy
            coming = abs(car['speed']) >= .3 and (dx*c+dy*s)*(-1. if back else 1.) > 0.    # moving towards it
            return coming and math.hypot(dx, dy) <= trig['dist']
        if trig['kind'] == 'meet':        # it gets to point as the car does (its own time there: lead s)
            v = car['speed']
            if abs(v) < .2:
                return False
            dx, dy = (c, s) if v > 0 else (-c, -s)
            along = (px-car['x'])*dx+(py-car['y'])*dy-half
            side = abs(-(px-car['x'])*dy+(py-car['y'])*dx)
            if along < -.5 or side > 4.:            # behind the car or off its way
                return False
            return max(0., along)/max(abs(v), .5) <= trig['lead']
        if trig['kind'] == 'reversing':
            if car['speed'] > -.2:
                return False
            d = math.hypot(px-(car['x']-c*half), py-(car['y']-s*half))
            return trig['lo'] <= d <= trig['hi']
        return False

    def zone_ahead(self, ped, car):
        """Distance along the route ahead (m, within 4 m) to where the car could no longer stop short of (its reaction
        and braking, STOP_REACT + |v|/STOP_DECEL s of its motion); None without one or when it stands in it already."""
        k = self.k
        zone = car_sweep(car, k['stop_react']+abs(car['speed'])/k['stop_decel'], step=.1)
        r = ped.route
        need = ped.radius+.3
        if any(point_gap(ped.p[0], ped.p[1], box)[0] < need for _, box in zone):
            return None
        travelled = math.hypot(r[ped.index][0]-ped.p[0], r[ped.index][1]-ped.p[1])
        i = ped.index
        while i < len(r) and travelled <= 4.:
            if any(point_gap(r[i][0], r[i][1], box)[0] < need for _, box in zone):
                return travelled
            if i+1 < len(r):
                travelled += math.hypot(r[i+1][0]-r[i][0], r[i+1][1]-r[i][1])
            i += 1
        return None

    def blocked_by_standing(self, ped, car):
        box = (car['x'], car['y'], car['yaw'], car['length'], car['width'])
        r = ped.route
        travelled, i = 0., ped.index
        while i < len(r) and travelled <= 4.:
            if point_gap(r[i][0], r[i][1], box)[0] < self.k['detour_margin']*.6+ped.radius:
                return True
            if i+1 < len(r):
                travelled += math.hypot(r[i+1][0]-r[i][0], r[i+1][1]-r[i][1])
            i += 1
        return False

    def reroute(self, ped, car, t):
        """A route round the standing car to the same end; else (after waiting) to another exit."""
        ped.next_detour = t+self.k['detour_every']
        route = None
        for m in (self.k['detour_margin'], .15):      # (close by its body: a narrower berth)
            box = (car['x'], car['y'], car['yaw'], car['length']+2*m, car['width']+2*m)
            route = self.map_of(ped).route(ped.p, ped.route[-1], extra=[box])
            if route is not None:
                break
        if route is None and self.exits and ped.yield_since is not None and t-ped.yield_since > 3.:
            for goal in sorted(self.exits, key=lambda e: -math.hypot(e[0]-car['x'], e[1]-car['y']))[:3]:
                route = self.map_of(ped).route(ped.p, goal, extra=[box])
                if route is not None:
                    ped.events.append(dict(t=round(t, 2), event='new_exit'))
                    break
        if route is not None and len(route) >= 2:
            ped.route, ped.index, ped.detoured = route, 0, True
            ped.events.append(dict(t=round(t, 2), event='detour'))
            return True
        return False

    def route_round(self, ped, others, t):
        """Its route again, round the given pedestrians (boxes of 1 m where they stand)."""
        boxes = [(o.p[0], o.p[1], 0., 1., 1.) for o in others]
        route = self.map_of(ped).route(ped.p, ped.route[-1], extra=boxes)
        if route is not None and len(route) >= 2:
            ped.route, ped.index = route, 0
            ped.events.append(dict(t=round(t, 2), event='round_pedestrian'))
            return True
        return False

    def move_on(self, standing, walker, t):
        """STANDING (arrived) blocks WALKER where it cannot be passed (a narrow gap): it walks on, to the nearest exit
        that takes it further from the walker and is not where the walker goes."""
        here = math.hypot(standing.p[0]-walker.p[0], standing.p[1]-walker.p[1])
        goal = walker.route[-1]
        for e in sorted(self.exits, key=lambda e: math.hypot(e[0]-standing.p[0], e[1]-standing.p[1])):
            if math.hypot(e[0]-walker.p[0], e[1]-walker.p[1]) < here+1. or math.hypot(e[0]-goal[0], e[1]-goal[1]) < 2.5:
                continue
            route = self.map_of(standing).route(standing.p, e)
            if route is not None and len(route) >= 2:
                standing.route, standing.index, standing.mode, standing.status = route, 0, 'walking', 'walking'
                standing.anchor, standing.anchor_t, standing.stuck = standing.p, t, 0
                standing.events.append(dict(t=round(t, 2), event='moving_on'))
                return True
        return False

    def mill_step(self, ped, car, t):
        """A milling pedestrian at the end of its leg: True while it stands there (its pause); False once it walks on
        (a new leg, routed round the car's body) or, past mill['until'], out to an exit away from the car."""
        m = ped.mill
        if m.get('pause_until') is None:
            lo, hi = m['long_pause'] if m.get('next_long') else m['pause']
            m['pause_until'] = t+m['rng'].uniform(lo, hi)
            ped.events.append(dict(t=round(t, 2), event='milling_long' if m.get('next_long') else 'milling'))
        if t < m['pause_until']:
            ped.status = 'milling'
            return True
        m['pause_until'] = None
        extra = [] if car is None else [(car['x'], car['y'], car['yaw'], car['length']+1., car['width']+1.)]
        if t >= m['until']:
            m['leaving'] = True
            here = 0. if car is None else math.hypot(ped.p[0]-car['x'], ped.p[1]-car['y'])
            for e in sorted(self.exits, key=lambda e: math.hypot(e[0]-ped.p[0], e[1]-ped.p[1])):
                if car is not None and math.hypot(e[0]-car['x'], e[1]-car['y']) < here+1.:
                    continue
                route = self.map_of(ped).route(ped.p, e, extra=extra)
                if route is not None and len(route) >= 2:
                    ped.route, ped.index, ped.anchor, ped.anchor_t, ped.stuck = route, 0, ped.p, t, 0
                    ped.events.append(dict(t=round(t, 2), event='walking_out'))
                    break
            return False
        for _ in range(8):
            target, long = m['sample'](m['rng'], ped, car, [o for o in self.peds if o is not ped and o.mode != 'waiting'])
            if target is None:
                continue
            route = self.map_of(ped).route(ped.p, target, extra=extra)
            if route is not None and len(route) >= 2:
                ped.route, ped.index, ped.anchor, ped.anchor_t, ped.stuck = route, 0, ped.p, t, 0
                m['next_long'] = long
                return False
        m['pause_until'] = t+.5         # nowhere to go just now: it stands a moment more
        ped.status = 'milling'
        return True

    # ------------------------------------------------------------------ one tick
    def step(self, t, dt, car):
        """Advance every walking pedestrian one tick of dt s (ped.p must be set to where it is beforehand). car: dict x,
        y, yaw (rad), length, width, speed (signed, along the heading), yaw_rate, or None. Returns {name: (heading,
        speed)}."""
        k = self.k
        sweep = car_sweep(car, k['yield_horizon']) if car is not None and abs(car['speed']) >= k['car_standing'] else None
        standing = car is not None and abs(car['speed']) < k['car_standing']
        commands = {}
        for ped in self.peds:
            if ped.mode != 'walking':
                ped.speed = max(0., ped.speed-k['brake']*dt)        # standing still from where it was
                commands[ped.name] = (ped.heading, ped.speed)
                continue
            self.progress(ped)
            left = self.left_on_route(ped)
            near_end_held = (left < 2.5 and isinstance(ped.blocker, Pedestrian) and ped.blocker.mode != 'walking'
                             and ped.speed < .1)      # its end taken by one standing there: it stands here
            if ped.mill is not None and not ped.mill.get('errand') and not ped.mill.get('leaving') and \
                    t >= ped.start_t and ped.blocker is not None and ped.speed < .2 and t >= ped.mill.get('next_switch', 0.):
                # milling and held up (a pedestrian or the car's body in front): it does not wait - off somewhere else
                ped.mill['next_switch'] = t+.6
                ped.route, ped.index = [ped.p, ped.p], 0
                left = 0.
            if ped.mill is not None and not ped.mill.get('leaving') and t >= ped.start_t and \
                    (left < 1.2 or near_end_held or ped.mill.get('pause_until') is not None):
                # milling: near the end of its leg it walks straight on to the next place near the car (no slowing
                # to a stop: it is always on the move)
                if self.mill_step(ped, car, t):
                    ped.speed = max(0., ped.speed-k['brake']*dt)
                    commands[ped.name] = (ped.heading, ped.speed)
                    continue
                left = self.left_on_route(ped)
            if (left < k['arrive'] and ped.speed < .4) or near_end_held:
                ped.mode, ped.status = 'done', 'arrived'
                ped.speed = max(0., ped.speed-k['brake']*dt)
                commands[ped.name] = (ped.heading, ped.speed)
                ped.events.append(dict(t=round(t, 2), event='arrived'))
                continue
            # stuck on something the grid does not know (a kerb): route again, then give up and stand
            if math.hypot(ped.p[0]-ped.anchor[0], ped.p[1]-ped.anchor[1]) > k['stuck_m']:
                ped.anchor, ped.anchor_t = ped.p, t
            elif ped.speed > .3 and t-ped.anchor_t > k['stuck_s']:
                ped.stuck += 1
                ped.anchor_t = t
                ped.events.append(dict(t=round(t, 2), event='stuck'))
                if ped.mill is not None and not ped.mill.get('leaving'):
                    ped.route, ped.index = [ped.p, ped.p], 0        # milling: picks another place next tick
                    commands[ped.name] = (ped.heading, ped.speed)
                    continue
                route = self.map_of(ped).route(ped.p, ped.route[-1]) if ped.stuck < 3 else None
                if route is None and car is not None and self.exits:
                    # given up on its way: on to the nearest exit that takes it away from the car (never left standing by it)
                    here = math.hypot(ped.p[0]-car['x'], ped.p[1]-car['y'])
                    box = (car['x'], car['y'], car['yaw'], car['length']+1., car['width']+1.)
                    for e in sorted(self.exits, key=lambda e: math.hypot(e[0]-ped.p[0], e[1]-ped.p[1])):
                        if math.hypot(e[0]-car['x'], e[1]-car['y']) > here+1.:
                            route = self.map_of(ped).route(ped.p, e, extra=[box])
                            if route is not None and len(route) >= 2:
                                ped.events.append(dict(t=round(t, 2), event='new_exit'))
                                break
                            route = None
                if route is None:
                    ped.mode, ped.status = 'done', 'held_up'
                    ped.speed = max(0., ped.speed-k['brake']*dt)
                    commands[ped.name] = (ped.heading, ped.speed)
                    continue
                ped.route, ped.index = route, 0
            want = ped.pace
            status = 'walking'
            holding = t < ped.start_t       # in the scene from the start, standing at its start until START_T
            if holding and car is not None and ped.trigger is not None:
                # the car stands near it a while (it waits for it): it sets off anyway
                near = abs(car['speed']) < k['car_standing'] and (
                    math.hypot(ped.p[0]-car['x'], ped.p[1]-car['y']) < 7. or
                    math.hypot(ped.trigger['point'][0]-car['x'], ped.trigger['point'][1]-car['y']) < 6.)
                ped.car_wait = (ped.car_wait or t) if near else None
                if self.triggered(ped, car) or (ped.car_wait is not None and t-ped.car_wait > 3.):
                    ped.start_t, holding = t, False
                    ped.events.append(dict(t=round(t, 2), event='triggered'))
            elif holding and car is not None and abs(car['speed']) < .3 and \
                    math.hypot(ped.p[0]-car['x'], ped.p[1]-car['y']) < 8.:
                ped.start_t, holding = t, False     # the car has stopped near it (waits for it): it sets off
            ped.holding = holding
            if holding:
                want, status = 0., 'standing'
            # a pause on its way: standing there (loitering: a phone, a boot to load) or hesitating (then maybe a step back)
            if not holding and ped.pause is None:
                for pz in ped.pauses:
                    if not pz['done'] and math.hypot(ped.p[0]-pz['point'][0], ped.p[1]-pz['point'][1]) < .5:
                        pz['done'] = True
                        ped.pause = dict(pz, until=t+pz['dur'])
                        ped.events.append(dict(t=round(t, 2), event=pz['kind']))
                        break
            if ped.pause is not None:
                if t < ped.pause['until']:
                    want, status = 0., ped.pause['kind']
                else:
                    if ped.pause.get('balk'):
                        r = ped.route
                        j = min(ped.index+3, len(r)-1)
                        d = (ped.p[0]-r[j][0], ped.p[1]-r[j][1])
                        n = math.hypot(*d)
                        if n > 1e-6:
                            ped.balk = (t+k['balk_s'], (d[0]/n, d[1]/n))
                            ped.events.append(dict(t=round(t, 2), event='balking'))
                    ped.pause = None
            if ped.balk is not None and t >= ped.balk[0]:
                ped.balk = None
            # the car (one blind to it, while it drives along the aisle: not there)
            seen = car
            if car is not None and ped.blind is not None and car['speed'] > -.05 and \
                    abs(math.cos(car['yaw']-ped.blind['axis'])) > ped.blind['cos']:
                seen = None
            if seen is not None and not holding:
                if standing:
                    # in its way (or held up at its body: no push off it now): round it; until a way round is found it
                    # waits (a state kept between the route searches, so that after a while it takes another exit)
                    if self.blocked_by_standing(ped, car) or (ped.blocker == 'car' and ped.speed < .1):
                        if t >= ped.next_detour:
                            ped.round_ok = self.reroute(ped, car, t)
                        if not ped.round_ok and ped.mill is not None and not ped.mill.get('errand') and not ped.mill.get('leaving'):
                            ped.route, ped.index = [ped.p, ped.p], 0    # milling: no way round - off somewhere else
                            ped.round_ok = True
                        elif not ped.round_ok:
                            want, status = 0., 'waiting_round_car'
                    else:
                        ped.round_ok = True
                elif k['avoid_car']:
                    if t >= ped.impatient_until and ped.attentive:
                        d, first = self.conflict(ped, car, sweep)
                        if d is not None and first:
                            stand = max(0., d-k['yield_stand'])
                            want = min(want, math.sqrt(2.*k['brake']*.6*stand))
                            status = 'yielding'
                    # no one steps in front of a car that could no longer stop (it would be no test of the car)
                    d = self.zone_ahead(ped, car)
                    if d is not None:
                        want = min(want, math.sqrt(2.*k['brake']*.8*max(0., d-.2)))
                        if status == 'walking':
                            status = 'waiting_car'
            if car is not None and not holding:
                if status in ('yielding', 'waiting_round_car') and ped.pause is None:
                    if ped.yield_since is None:
                        ped.yield_since = t
                        ped.events.append(dict(t=round(t, 2), event=status))
                    elif t-ped.yield_since > k['yield_max']:
                        ped.impatient_until = t+k['impatient']
                        ped.yield_since = None
                        ped.events.append(dict(t=round(t, 2), event='impatient'))
                        want, status = ped.pace, 'walking'
                else:
                    ped.yield_since = None
            # held up by another pedestrian (two in a narrow gap, face to face): after MAKE_WAY_AFTER s the one of
            # lower priority (later in the list) steps aside and goes round; one held up by a pedestrian standing
            # still (arrived) goes round it
            other = ped.blocker if isinstance(ped.blocker, Pedestrian) else None
            if other is not None and ped.speed < .1:
                if ped.blocked_since is None:
                    ped.blocked_since = t
                elif t-ped.blocked_since > k['make_way_after'] and ped.make_way is None:
                    if other.mode != 'walking':
                        if not (other.status == 'arrived' and self.move_on(other, ped, t)):
                            self.route_round(ped, [other], t)
                    elif self.peds.index(ped) > self.peds.index(other):
                        d = (ped.p[0]-other.p[0], ped.p[1]-other.p[1])
                        n = max(math.hypot(*d), 1e-6)
                        ped.make_way = (t+k['make_way_s'], (d[0]/n, d[1]/n), other)
                        ped.events.append(dict(t=round(t, 2), event='making_way'))
                    ped.blocked_since = None
            else:
                ped.blocked_since = None
            if ped.make_way is not None and t >= ped.make_way[0]:
                self.route_round(ped, [ped.make_way[2]], t)
                ped.make_way = None
            # a car whose body is coming at it (forwards or backing) and near: it steps out of the way, off its
            # route, whatever it was doing (no one stands still to be run into)
            escape = None
            if car is not None and ped.attentive and not holding and k['avoid_car']:
                gap, (nx, ny) = point_gap(ped.p[0], ped.p[1], (car['x'], car['y'], car['yaw'], car['length'], car['width']))
                gap -= ped.radius
                closing = car['speed']*(math.cos(car['yaw'])*nx+math.sin(car['yaw'])*ny)
                if .1 < closing <= k['evade_speed_max'] and gap < k['evade_gap']+closing*k['evade_lead']:
                    escape = (nx, ny)
                    want, status = min(ped.pace*1.1, 1.6), 'stepping_aside'
            # slow to the route's end
            if escape is None:
                want = min(want, math.sqrt(2.*.8*max(0., left-.1)))
            goal = self.carrot(ped)
            e = (goal[0]-ped.p[0], goal[1]-ped.p[1])
            n = math.hypot(*e)
            e = (e[0]/n, e[1]/n) if n > 1e-9 else (math.cos(ped.heading), math.sin(ped.heading))
            if escape is not None:
                e = escape
            elif ped.balk is not None and not holding:
                e, want, status = ped.balk[1], min(ped.pace, .7), 'balking'
            elif ped.make_way is not None:
                e, want, status = ped.make_way[1], min(want, .7), 'making_way'
            if status != ped.status and status in ('stepping_aside',):
                ped.events.append(dict(t=round(t, 2), event=status))
            social = self.social(ped, seen)
            commands[ped.name] = self.integrate(ped, e, want, social, seen, dt)
            ped.status = status
        return commands

    def weight(self, ped, nx, ny):
        """Anisotropy: 1 for what lies straight ahead, LAMBDA straight behind. (nx, ny) points from it to the walker."""
        cos_phi = -(nx*math.cos(ped.heading)+ny*math.sin(ped.heading))
        return self.k['lam']+(1.-self.k['lam'])*.5*(1.+cos_phi)

    def social(self, ped, car):
        """Moussaid et al. 2009: from each other pedestrian j, with D = lambda (v_i - v_j) + e_ij (e_ij: the unit vector
        from i to j), t = D / |D|, n its normal to the left, B = gamma |D|, d the centres' distance and theta the angle
        from t to e_ij (+ eps B, the side bias), f = -A exp(-d/B) [exp(-(n' B theta)^2) t + K exp(-(n B theta)^2) n],
        K = sign(theta) (Eqs. 4-6); from parked cars and posts the wall force a exp(-d/b) along their normal."""
        k = self.k
        fx = fy = 0.
        vix, viy = ped.speed*math.cos(ped.heading), ped.speed*math.sin(ped.heading)
        for other in self.peds:
            if other is ped or other.mode == 'waiting':
                continue
            ex, ey = other.p[0]-ped.p[0], other.p[1]-ped.p[1]
            d = math.hypot(ex, ey)
            if d > k['ped_range'] or d < 1e-6:
                continue
            ex, ey = ex/d, ey/d
            vjx, vjy = other.speed*math.cos(other.heading), other.speed*math.sin(other.heading)
            dx, dy = k['m_lambda']*(vix-vjx)+ex, k['m_lambda']*(viy-vjy)+ey
            dn = math.hypot(dx, dy)
            if dn < 1e-6:
                continue
            tx, ty = dx/dn, dy/dn
            nx, ny = -ty, tx
            b = k['m_gamma']*dn
            theta = math.atan2(tx*ey-ty*ex, tx*ex+ty*ey)+k['m_eps']*b
            kk = 1. if theta >= 0. else -1.
            base = -k['m_a']*math.exp(-d/b)
            fv = base*math.exp(-(k['m_n2']*b*theta)**2)
            ft = base*kk*math.exp(-(k['m_n']*b*theta)**2)
            fx, fy = fx+fv*tx+ft*nx, fy+fv*ty+ft*ny
        for box in self.map.boxes:
            if abs(box[0]-ped.p[0]) > 5. or abs(box[1]-ped.p[1]) > 5.:
                continue
            gap, (nx, ny) = point_gap(ped.p[0], ped.p[1], box)
            if gap > k['obs_range']:
                continue
            a = k['wall_a']*math.exp(-max(0., gap-ped.radius)/k['wall_b'])
            fx, fy = fx+a*nx, fy+a*ny
        if car is not None and k['avoid_car'] and abs(car['speed']) < k['car_standing']:
            gap, (nx, ny) = point_gap(ped.p[0], ped.p[1], (car['x'], car['y'], car['yaw'], car['length'], car['width']))
            if gap < k['car_range']:
                a = k['car_a']*math.exp((ped.radius-gap)/k['car_b'])*self.weight(ped, nx, ny)
                fx, fy = fx+a*nx, fy+a*ny
        n = math.hypot(fx, fy)
        if n > k['force_max']:
            fx, fy = fx*k['force_max']/n, fy*k['force_max']/n
        return fx, fy

    def integrate(self, ped, e, want, social, car, dt):
        """Headed update: the force along the heading changes the speed (>= 0), its direction turns the heading."""
        k = self.k
        hx, hy = math.cos(ped.heading), math.sin(ped.heading)
        vx, vy = ped.speed*hx, ped.speed*hy
        fx = (want*e[0]-vx)/k['tau']+social[0]
        fy = (want*e[1]-vy)/k['tau']+social[1]
        along = fx*hx+fy*hy
        along = min(ped.accel or k['accel'], max(-k['brake_force'], along))
        speed = min(max(0., ped.speed+along*dt), max(ped.pace*1.25, want))
        # where to face: the velocity bent by the force; slow, the way it wants to go (turning on the spot)
        if ped.speed > k['slow']:
            dx, dy = vx+fx*k['turn_lead'], vy+fy*k['turn_lead']
        else:
            dx, dy = e[0]*max(want, .3)+social[0]*k['turn_lead'], e[1]*max(want, .3)+social[1]*k['turn_lead']
        if math.hypot(dx, dy) > 1e-6:
            err = wrap(math.atan2(dy, dx)-ped.heading)
            limit = k['turn_max'] if ped.speed > k['slow'] else k['turn_max_slow']
            ped.heading = wrap(ped.heading+max(-limit, min(limit, k['turn_gain']*err))*dt)
            if abs(err) > 1.2:          # a sharp turn: slow down into it, do not swing wide
                floor = .45 if ped.mill is not None and not ped.mill.get('leaving') else 0.   # milling: turns walking
                speed = min(speed, max(min(floor, speed), ped.speed-k['brake']*dt))
        # hard check: never faster than it can stop before the car's body or a pedestrian ahead
        limit, ped.blocker = self.hard_limit(ped, car)
        if limit >= speed:
            ped.blocker = None
        # braking no harder than EMERGENCY (a car cutting in just ahead): the margins (HARD_CAR, HARD_PED) take the rest
        speed = max(min(speed, limit), ped.speed-k['emergency']*dt)
        ped.speed = speed
        return ped.heading, speed

    def hard_limit(self, ped, car):
        """The most speed with which it can still stop (HARD_BRAKE) before the car's body (a standing car only, unless
        AVOID_CAR) (+HARD_CAR, now and where it
        will be in 0.4 and 0.8 s) or another pedestrian ahead (+HARD_PED) straight along its heading; and what binds
        it (None, 'car' or the other pedestrian)."""
        k = self.k
        hx, hy = math.cos(ped.heading), math.sin(ped.heading)
        room, blocker = 9., None
        # (a moving car: none; a milling pedestrian: the moving car's body where it is now - it does not walk into the
        # car's side, it does not keep out of where the car is going)
        guard_only = ped.mill is not None and not (k['avoid_car'] or abs(car['speed']) < k['car_standing']) \
            if car is not None else False
        if car is not None and (k['avoid_car'] or abs(car['speed']) < k['car_standing'] or guard_only):
            v = car['speed']
            boxes = [(car['x']+v*s*math.cos(car['yaw']), car['y']+v*s*math.sin(car['yaw']), car['yaw'], car['length'],
                      car['width']) for s in ((0., .4, .8) if abs(v) > .05 and not guard_only else (0.,))]
            for box in boxes:
                gap0 = point_gap(ped.p[0], ped.p[1], box)[0]-ped.radius-k['hard_car']
                if gap0 > 3.:
                    continue
                s = 0.
                while s < 3.:
                    s += .1
                    q = (ped.p[0]+hx*s, ped.p[1]+hy*s)
                    gap = point_gap(q[0], q[1], box)[0]-ped.radius-k['hard_car']
                    if gap < 0. and gap < gap0-.02:          # walking into it
                        if s-.1 < room:
                            room, blocker = s-.1, 'car'
                        break
        for other in self.peds:
            if other is ped or other.mode == 'waiting':
                continue
            dx, dy = other.p[0]-ped.p[0], other.p[1]-ped.p[1]
            d = math.hypot(dx, dy)
            if d > 2.5 or d < 1e-6:
                continue
            if (dx*hx+dy*hy)/d > .4:              # the other is ahead of it
                r = d-ped.radius-other.radius-k['hard_ped']
                if r < room:
                    room, blocker = r, other
        return math.sqrt(2.*k['hard_brake']*max(0., room)), blocker
