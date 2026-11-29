"""Rule teacher for the Flow retraining data, driving as a person would, in place of the Oracle's search:

  walker coming along the aisle at the car (sideways in the top view): back off while moving to the side away from
  it until there is room to pass, then drive past it slowly, parallel to the aisle; after it the parking teacher
  takes over again (on past the slot, then reverse in, as usual);
  walker crossing the aisle (top to bottom): if its line lies ahead of the car's front, stop and let it pass; if it
  would walk into the car's side, back off until the front is 1 m behind its line, then stop and let it pass;
  no walker in the way: carry on in the current direction with the planner's steer.

Same frame and action format as the Oracle (flow_oracle): the car's actor frame (x forward, y right), chunks of
4 x 0.2 s [steer (normalized, x 0.981 rad), speed fraction (x 12 km/h forward, x 10 km/h reverse)] with gears
F 0 / STOP 1 / R 2. Every chunk is rolled out with the Oracle's vehicle model and refused (the next safer choice,
finally a stop) if the car would touch a parked car within it or the 0.5 s after.
"""
import math
import os

import numpy as np

import safety as flow_oracle

HALF_LENGTH, HALF_WIDTH = 2.4, 1.1          # model3, rounded up
WALKER_RADIUS = .35
PASS_CLEARANCE = .35                         # side gap kept when passing a walker (0.6 made every detour wait for 7-9 m)
BACK_SPEED, PASS_SPEED, CARRY_SPEED = .9, .45, .4    # 9 km/h reverse (clearly faster than a walker); 5.4 / 4.8 km/h forward
LOOKAHEAD = 4.                               # pure pursuit while passing, m
SHIFT_LOOKAHEAD, SHIFT_OVERSHOOT = 5.0, .25   # moving aside: shorter look-ahead, aim 0.25 m beyond the needed offset
CHECK_STEPS = 13                             # 0.8 s chunk + 0.5 s braking


def walker_state(actor):
    p = np.asarray(actor['positions'], float)
    return p[0], (p[min(10, len(p)-1)]-p[0])/(.1*min(10, len(p)-1))


def free(mask200, x, y):
    """True where the 200 x 200 / 0.1 m mask (row r: x = 10-(r+.5)/10, column c: y = -10+(c+.5)/10) is free;
    outside it counts as free (unknown)."""
    r, c = int((10.-x)/.1), int((y+10.)/.1)
    return not (0 <= r < 200 and 0 <= c < 200) or not mask200[r, c]


def corridor_free(mask200, px, py, d, reach=6., ahead=None):
    """A car-wide lane (plus 0.15 m) free along the aisle direction d through the point (px, py), reach metres
    either way: room for the car on that line. ahead: only from -reach to +ahead along d (a car backing onto the
    lane leaves what is ahead of it behind)."""
    n = np.array([-d[1], d[0]])
    for s in np.arange(-reach, (reach if ahead is None else ahead)+1e-6, .3):
        for k in np.arange(-HALF_WIDTH-.15, HALF_WIDTH+.16, .25):
            q = np.array([px, py])+d*s+n*k
            if not free(mask200, q[0], q[1]):
                return False
    return True


def pursuit_steer(x_ahead, y_target):
    """Normalized steer to reach (x_ahead, y_target) of the car frame (x_ahead < 0: reversing; same sign rule)."""
    curvature = 2.*y_target/max(1e-3, x_ahead**2+y_target**2)
    return float(np.clip(math.atan(curvature*flow_oracle.WHEELBASE_M)/flow_oracle.MAX_STEER_RAD, -1., 1.))


DETOUR_SPEED = PASS_SPEED*12./3.6     # m/s along a detour
DETOUR_GAP = .2             # walker clearance kept along a detour, m
DETOUR_START_GAP = .3      # ... and asked for before starting one
LANE_MARGIN = .15          # the side lane aimed this much beyond PASS_CLEARANCE (the car lags the lane)
DETOUR_LOOKAHEAD = 3.5      # pure pursuit on the detour path, m


DETOUR_STEERS = (.4, .6, .8, 1.)            # normalized steer of the lane shift
DETOUR_TIMES = (.6, .9, 1.2, 1.5)            # seconds each way of the S
DETOUR_EXTRA = 1.                            # the car's rear this far past the walker before turning back, m


def drive(profile, state, duration, walker=None, velocity=None):
    """The Oracle's vehicle model (flow_oracle.rollout: accel 2, decel 4 m/s^2, steer rate 2 /s, curvature
    tan(steer x 0.981 rad) / 3.005 m, gear changes at rest) driven by profile(t, phase) -> (gear, speed fraction,
    steer); phase becomes 1 once the car's rear is DETOUR_EXTRA past the walker (along its line). Returns poses
    [n, 3] (x, y, yaw in the car frame) every 0.1 s and the commands of the first 0.8 s."""
    x = y = yaw = 0.
    # the wheel as it is now (state['steer_now']: the applied steer); base_steer_normalized is the planner's
    steer = float(state.get('steer_now', state.get('base_steer_normalized', 0.)))
    speed = abs(float(state.get('speed_kmh', 0.)))/3.6
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    poses, commands, phase = [], [], 0
    if walker is not None:
        e = -velocity/float(np.hypot(*velocity))
    for k in range(int(round(duration/.1))):
        t = k*.1
        if walker is not None and phase == 0:
            w = walker+velocity*t
            if float(e @ np.array([x, y]))-HALF_LENGTH-DETOUR_EXTRA > float(e @ w):
                phase = 1
        gear, fraction, wanted = profile(t, phase)
        requested = 1 if gear == 0 else -1 if gear == 2 else 0
        if requested and requested != direction and speed <= .25/3.6:
            direction = requested
        braking = requested == 0 or requested != direction
        old = speed
        speed = max(0., speed-.4) if braking else max(0., speed+float(np.clip(fraction*(12. if gear == 0 else 10.)/3.6-speed, -.4, .2)))
        steer += float(np.clip(wanted-steer, -.2, .2))
        ds = direction*(old+speed)*.05
        curvature = math.tan(steer*flow_oracle.MAX_STEER_RAD)/flow_oracle.WHEELBASE_M
        yaw0 = yaw
        yaw += ds*curvature
        if abs(curvature) < 1e-8:
            x += ds*math.cos(yaw0)
            y += ds*math.sin(yaw0)
        else:
            x += (math.sin(yaw)-math.sin(yaw0))/curvature
            y += (-math.cos(yaw)+math.cos(yaw0))/curvature
        poses.append((x, y, yaw))
        if k < 8 and k % 2 == 0:
            commands.append((gear, fraction, wanted))
    return np.asarray(poses), commands


_OCCUPIED = [None, None]     # (mask, its occupied cell centres in the car frame [n, 2]) of the last mask seen


def occupied_points(mask200):
    """Centres of the occupied cells of the 0.1 m mask (car frame), cached for the mask object of this decision."""
    if _OCCUPIED[0] is not mask200:
        rows, cols = np.nonzero(mask200)
        _OCCUPIED[0], _OCCUPIED[1] = mask200, np.stack((10.-(rows+.5)*.1, -10.+(cols+.5)*.1), 1)
    return _OCCUPIED[1]


def body_free(mask200, poses, every=2, skip=None):
    """No occupied mask cell inside the car body (HALF_LENGTH x HALF_WIDTH box) at every `every`-th pose; skip
    (centre, radius): cells of that obstacle are ignored (a prop being gone round is checked against its box with
    the clearance instead). The body as a box, not 15 points on it: the points, 1.1-1.2 m apart, let a cone or a
    bin through (plans passed as free ran into props)."""
    points = occupied_points(np.asarray(mask200, bool))
    poses = np.asarray(poses, float)[::every]
    if not len(points) or not len(poses):
        return True
    if skip is not None:
        points = points[np.hypot(points[:, 0]-skip[0][0], points[:, 1]-skip[0][1]) > skip[1]+.1]
    reach = math.hypot(HALF_LENGTH, HALF_WIDTH)+.1
    near = (points[:, 0] > poses[:, 0].min()-reach) & (points[:, 0] < poses[:, 0].max()+reach) & \
        (points[:, 1] > poses[:, 1].min()-reach) & (points[:, 1] < poses[:, 1].max()+reach)
    points = points[near]
    if not len(points):
        return True
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    dx, dy = points[None, :, 0]-poses[:, 0, None], points[None, :, 1]-poses[:, 1, None]
    inside = (np.abs(c*dx+s*dy) <= HALF_LENGTH) & (np.abs(-s*dx+c*dy) <= HALF_WIDTH)
    return not bool(inside.any())


DETOUR_LOOKAHEADS = (2.5, 3., 4., 5., 6.5)   # pursuit look-ahead of the lane shift: short = sharper


MAX_LANE_ANGLE = math.radians(15.)          # the car never points more than this across the aisle


# an option, off by default: the lane shifts round a walker or a prop, forwards and backwards, may turn the car
# FLOW_SHIFT_ANGLE degrees across the aisle (15: 6 m to move 1.7 m aside, so close walkers have no forward detour
# and the car backs 6 m and more; tried: 25); the staging to the parking start keeps 15. The training rows were
# labelled with the defaults here (15, no LET_PASS_MOVING).
SHIFT_ANGLE = math.radians(float(os.environ.get('FLOW_SHIFT_ANGLE', '15')))
# ... and stopping to let a walker by, whose line is clear of the car, also while the car still rolls
LET_PASS_MOVING = os.environ.get('FLOW_LET_PASS_MOVING', '0') == '1'


def lane_reach(lookahead, lateral, angle=None):
    """Pursuit distance along the aisle to a lane `lateral` metres to the side: at least `lookahead`, and long enough
    that the car turns at most MAX_LANE_ANGLE across the aisle (always parallel to the aisle, a slight turn only to
    move aside, then parallel again)."""
    return max(lookahead, abs(lateral)/math.tan(SHIFT_ANGLE if angle is None else angle))


def travel_speed(gear):
    """m/s of a detour: PASS_SPEED of 12 km/h forwards, of 10 km/h in reverse."""
    return PASS_SPEED*(12. if gear == 0 else 10.)/3.6


def drive_lane(state, walker, velocity, lane, home, lookahead, start, duration, gear=0, pass_extra=0.):
    """The detour driven in closed loop through the Oracle's vehicle model, in gear `gear` (0 forwards towards a
    walker coming at the front, 2 backwards towards one coming from behind; stopping first if the car moves the
    other way): pure pursuit onto the lane `lane` (lateral position across the aisle, car frame of now) until the
    car's far end is DETOUR_EXTRA past the walker, then onto `home` (the car's own line) parallel to the aisle.
    Returns poses [n, 3] every 0.1 s and the commands (gear, speed fraction, steer) of the first 0.8 s."""
    e = -velocity/float(np.hypot(*velocity))          # the car's way along the aisle (against the walker)
    m = np.array([-e[1], e[0]])
    x = y = yaw = 0.
    steer = float(state.get('steer_now', state.get('base_steer_normalized', 0.)))
    speed = abs(float(state.get('speed_kmh', 0.)))/3.6
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    poses, commands, passed = [], [], False
    for k in range(int(round(duration/.1))):
        t = k*.1
        here = np.array([x, y])
        if not passed and float(e @ here)-HALF_LENGTH-DETOUR_EXTRA-pass_extra > float(e @ (walker+velocity*t)):
            passed = True
        if t < start:
            g, fraction, wanted = 1, 0., 0.
        else:
            goal_lane = home if passed else lane
            reach = lane_reach(lookahead, goal_lane-float(m @ here))
            target = (float(e @ here)+reach)*e+goal_lane*m-here
            c, s = math.cos(yaw), math.sin(yaw)
            g, fraction, wanted = gear, PASS_SPEED, pursuit_steer(c*target[0]+s*target[1], -s*target[0]+c*target[1])
        requested = 1 if g == 0 else -1 if g == 2 else 0
        if requested and requested != direction and speed <= .25/3.6:
            direction = requested
        braking = requested == 0 or requested != direction
        old = speed
        speed = max(0., speed-.4) if braking else \
            max(0., speed+float(np.clip(fraction*(12. if g == 0 else 10.)/3.6-speed, -.4, .2)))
        steer += float(np.clip(wanted-steer, -.2, .2))
        ds = direction*(old+speed)*.05
        curvature = math.tan(steer*flow_oracle.MAX_STEER_RAD)/flow_oracle.WHEELBASE_M
        yaw0 = yaw
        yaw += ds*curvature
        if abs(curvature) < 1e-8:
            x += ds*math.cos(yaw0)
            y += ds*math.sin(yaw0)
        else:
            x += (math.sin(yaw)-math.sin(yaw0))/curvature
            y += (-math.cos(yaw)+math.cos(yaw0))/curvature
        poses.append((x, y, yaw))
        if k < 8 and k % 2 == 0:
            commands.append((g, fraction, wanted))
    return np.asarray(poses), commands


def as_chunk(commands):
    actions = np.array([[w, f if g != 1 else 0.] for g, f, w in commands], np.float32)
    gears = np.array([g for g, _, _ in commands], np.int64)
    return actions, gears


def detour(walker, velocity, mask200, state, memory, gear=0, radius=WALKER_RADIUS, key='walker',
           clearance=None, others=None, extent=None, centre_across=None, struck=()):
    """As the detour optimiser bypasses a static obstacle, in gear `gear` (0: forwards past a walker coming at the
    front; 2: backwards past one coming from behind, the mirror of it): onto a lane beside the walker's line (the
    car's side of it, else the other: needed = half width + walker + 0.6 m off it), past the walker, and back onto
    the car's own line, parallel to the aisle. Both sides and every look-ahead are driven in closed loop through
    the vehicle model and kept if the body stays DETOUR_START_GAP clear of the walker's exact future and off every
    parked car; the smallest lateral excursion is taken. The lanes are remembered relative to the walker's line
    (memory['plan']), so the detour carries on decision after decision while the rest of it, driven from where
    the car is, stays DETOUR_GAP clear; otherwise it is dropped. Returns (actions [4, 2], gears [4], side) or None."""
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    wanted = 1 if gear == 0 else -1
    moving = float(state.get('speed_kmh', 0.))/3.6
    speed = float(np.hypot(*velocity))
    e = -velocity/speed
    m = np.array([-e[1], e[0]])
    s_w, l_w = float(e @ walker), float(m @ walker)
    # aim a little beyond the clearance asked for; a prop (it does not move) is passed closer than a walker
    clearance = (PASS_CLEARANCE, LANE_MARGIN, DETOUR_START_GAP, DETOUR_GAP) if clearance is None else clearance
    # extent (half along, half across the car's way): a group of props gone round as one box (one lane past all)
    along, across = (radius, radius) if extent is None else extent
    needed = HALF_WIDTH+across+clearance[0]+clearance[1]
    start = (moving/4.+.2) if direction != wanted and moving > .05 else 0.     # standing: change gear at once
    v = travel_speed(gear)
    duration = min(12., start+max(0., abs(s_w)-HALF_LENGTH)/(v+speed)+(2*HALF_LENGTH+DETOUR_EXTRA+6.+2*(along-radius))/v)

    def check(lane, home, lookahead, needed_gap):
        poses, commands = drive_lane(state, walker, velocity, lane, home, lookahead, start, duration, gear,
                                     pass_extra=along-radius)
        times = (np.arange(len(poses))+1)*.1
        walkers = np.zeros((len(poses), 1, 6))
        walkers[:, 0, 0:2] = walker+np.outer(times, velocity)
        walkers[:, 0, 2:4] = e if extent is not None else (1., 0.)
        walkers[:, 0, 4] = along
        walkers[:, 0, 5] = across
        if float(flow_oracle.sat_gaps(poses, np.zeros(len(poses)), walkers).min()) < needed_gap:
            return None
        if not body_free(mask200, poses, skip=(walker, math.hypot(along, across) if extent is not None else radius)
                         if key != 'walker' else None):
            return None
        return poses, commands

    # centre_across (a prop): where the aisle centre line lies across the car's way. A side whose lane is more than
    # AISLE_LANE_MAX off it (along the parked cars' noses) is barred while the other side's lane is within it and
    # free abreast of the prop - unless the car is beside the prop already
    barred = set()
    if key == 'prop':
        memory.pop('prop_lane', None)
    if key == 'prop' and not (s_w < HALF_LENGTH+along+1. and abs(l_w) > HALF_WIDTH+across):
        lane_of = {side: 0. if side*(l_w+side*needed) < 0 else l_w+side*needed for side in (1., -1.)}

        def open_lane(lane):
            for s in np.arange(-3., 3.01, .3):
                for k in np.linspace(-HALF_WIDTH, HALF_WIDTH, 9):
                    q = e*(s_w+s)+m*(lane+k)
                    if not free(mask200, q[0], q[1]):
                        return False
            return True

        for side in (1., -1.):
            if centre_across is not None and open_lane(lane_of[-side]) and \
                    abs(lane_of[side]-centre_across) > AISLE_LANE_MAX >= abs(lane_of[-side]-centre_across):
                barred.add(side)
            # ... and a side whose detour was given up before this prop once (struck: the mask ends 10 m from the car -
            # a parked car's nose on that lane came into it only on the way, the detour was dropped, the car backed
            # until the nose was out of the mask again and set off on the same side)
            if side in struck and -side not in struck:
                barred.add(side)
        if len(barred) == 1:
            memory['prop_lane'] = lane_of[-next(iter(barred))]
        else:
            barred = set()
    plan = memory.get('plan')
    if plan is not None and plan.get('key', 'walker') == key and plan.get('side') in barred:
        memory.pop('plan', None)
        plan = None
    keep_side, start_gap = 0., clearance[2]
    if plan is not None and plan.get('gear', 0) == gear and plan.get('key', 'walker') == key:
        found = check(l_w+plan['lane'], l_w+plan['home'], plan['lookahead'], clearance[3])
        if found is not None:
            return as_chunk(found[1])+(plan['name'],)
        # the car lags the plan (CARLA's launch in reverse): plan the detour afresh on the running margin, the same
        # side first, before giving it up (test: dropping it ran the car 28 m forwards and back)
        keep_side, start_gap = plan['side'], clearance[3]
        memory.pop('plan', None)
    elif plan is None and key == 'prop' and s_w < HALF_LENGTH+along+1. and abs(l_w) > HALF_WIDTH+across:
        # no plan remembered, the car already beside the prop on one side (its front past the prop's near end, clear
        # of its line): that side, on the running margin - what the remembered plan would give, from the state alone
        # (else the start margin fails the side half-way past and the other side is chosen)
        keep_side, start_gap = -math.copysign(1., l_w), clearance[3]
    plans = []
    for side in (1., -1.):
        if side in barred:
            continue
        lane = l_w+side*needed
        if side*lane < 0:
            lane = 0.                   # the car's own line is already clear of the walker on that side
        for lookahead in DETOUR_LOOKAHEADS:
            found = check(lane, 0., lookahead, start_gap)
            if found is None:
                continue
            poses, commands = found
            excursion = float(np.max(np.abs(poses[:, 0]*m[0]+poses[:, 1]*m[1])))
            # others (the props after this one): a side whose lane runs into one within OTHERS_AHEAD further on is
            # taken last (the shorter way round the first prop may be the side the next one sits on; the car backed and
            # tried that side again and again)
            blocked = any(s_w < float(e @ o) < s_w+OTHERS_AHEAD and abs(float(m @ o)-lane) < HALF_WIDTH+h+clearance[0]
                          for o, h in (others or ()))
            plans.append((excursion, -lookahead, side, lane, lookahead, commands, blocked))
    if not plans:
        return None
    _, _, side, lane, lookahead, commands, _ = min(
        plans, key=lambda p: (keep_side != 0. and p[2] != keep_side, p[6], p[0], p[1]))
    # side named in the car's frame: m points to the car's right when e is its forward direction
    name = ('right' if side > 0 else 'left') if gear == 0 else ('left' if side > 0 else 'right')
    memory['plan'] = dict(lane=lane-l_w, home=-l_w, lookahead=lookahead, name=name, gear=gear, side=side, key=key)
    return as_chunk(commands)+(name,)


AISLE_FROM_SLOT = 5.45                       # slot centre to aisle centre line, m (the lot's geometry)
STAGE_LATERAL, STAGE_HEADING = flow_oracle.STAGE_LATERAL, flow_oracle.STAGE_HEADING
STAGE_PAST = flow_oracle.STAGE_PAST          # m past the slot centre along the aisle: where the CAA / DDP data start
                                             # their half-circle reverse (gear change: aisle centre, 5.5 m past, parallel)
STAGE_MAX = flow_oracle.STAGE_MAX            # ... and not further: past it the Flow backs up to it
STAGE_LOOKAHEAD = 3.                         # pursuit onto the centre line (a short range to line up in)
STAGE_SPEED = .3                             # 3.6 km/h, slowly


def aisle_frame(goal):
    """The aisle at the goal slot in the car frame: the centre line's point abreast of the slot, the aisle
    direction closer to the car's heading, and the car's position along (s, negative before the slot) and across
    (lateral) it, and its heading error."""
    gx, gy, gyaw = goal
    centre = np.array([gx, gy])+AISLE_FROM_SLOT*np.array([math.cos(gyaw), math.sin(gyaw)])   # parked cars face it
    a = np.array([-math.sin(gyaw), math.cos(gyaw)])
    if a[0] < 0:
        a = -a
    n = np.array([-a[1], a[0]])
    s = float(a @ -centre)
    lateral = float(n @ -centre)
    heading = math.atan2(a[1], a[0])       # the car's x axis is (1, 0): the error is the aisle's angle
    return centre, a, n, s, lateral, heading


def staged(goal):
    """True where the parking planner takes over well: where the CAA / DDP data start their
    half-circle reverse - STAGE_PAST..STAGE_MAX past the slot in the car's direction, on the aisle centre line,
    parallel to it."""
    _, _, _, s, lateral, heading = aisle_frame(goal)
    return STAGE_PAST <= s <= STAGE_MAX and abs(lateral) <= STAGE_LATERAL and abs(heading) <= STAGE_HEADING


def stage_gear(goal):
    """2 if the car is past the start point of the reverse parking (it backs up to it), else 0."""
    _, _, _, s, _, _ = aisle_frame(goal)
    return 2 if s > STAGE_MAX else 0


STAGE_TARGET = 5.7                           # the start point aimed at: this far past the slot centre
LOT_END_CLEAR = 5.6                          # m before the lot's end ahead on the aisle: the car's centre goes no further
#                                              (0.5 m on its front wheels drop off the lot's edge; with 5.3 a run-up at 1 m/s
#                                              still stopped 0.3 m past it and a flight at 2.4 m/s 0.45 m) - and the
#                                              start point moves back with it (stage_shift)


def aisle_room(goal, mask200):
    """s (m past the slot) up to which the car's centre may go forward along the aisle: LOT_END_CLEAR before the first
    occupied cell of the centre line beyond 6 m past the slot (the lot's end); where the mask shows none, no limit."""
    if mask200 is None:
        return 1e9
    centre, a, _, _, _, _ = aisle_frame(goal)
    mask = np.asarray(mask200, bool)
    for along in np.arange(6., 18., .2):
        x, y = centre+a*along
        if abs(x) >= 10. or abs(y) >= 10.:
            break
        if not free(mask, x, y):
            return float(along)-LOT_END_CLEAR
    return 1e9


def lot_end_at(mask, centre, a, along):
    """True where the lot ends at `along` on the aisle: occupied on the centre line and 1.2 m either side of it (a
    prop is narrower, the parked cars stand beside the aisle)."""
    n = np.array([-a[1], a[0]])
    for k in (-1.2, 0., 1.2):
        x, y = centre+a*along+n*k
        if abs(x) >= 10. or abs(y) >= 10. or free(mask, x, y):
            return False
    return True


def back_room(goal, mask200):
    """Metres the car's centre may still go BACKWARDS along the aisle: LOT_END_CLEAR before the lot's end behind it
    (else the rear wheels can drop off the lot's edge: the mask's bound is 4.8 m behind the centre);
    where the mask shows no end, no limit."""
    if mask200 is None:
        return 1e9
    centre, a, _, s, _, _ = aisle_frame(goal)
    mask = np.asarray(mask200, bool)
    for back in np.arange(0., 14., .2):
        if lot_end_at(mask, centre, a, s-back):
            return float(back)-LOT_END_CLEAR
    return 1e9


AISLE_LANE_MAX = 1.6        # m off the aisle centre line: a prop detour's lane further out runs along the parked cars' noses
STAGE_END_LATERAL, STAGE_END_HEADING = .8*STAGE_LATERAL, .8*STAGE_HEADING     # a plan must end this well lined up
STAGE_SPEED_FAR, STAGE_SLOW_WITHIN = .5, 4.     # 6 km/h until 4 m before a segment's end, then STAGE_SPEED
STAGE_AWAY = (2., 3., 4.5, 6.)               # run-up lengths tried when one pass cannot line the car up


def drive_stage(state, centre, a, n, segments, duration=30.):
    """The vehicle model driving `segments` [(gear, s_end), ...] in closed loop: pure pursuit onto the aisle centre
    line (look-ahead long enough for MAX_LANE_ANGLE) in that gear until s (along the aisle from the slot) passes
    s_end, a stop, the next. Returns poses [n, 3], the first 0.8 s of commands, the final (s, lateral, heading)
    and the distance driven; None if the segments do not finish within `duration`."""
    x = y = yaw = 0.
    steer = float(state.get('steer_now', state.get('base_steer_normalized', 0.)))
    speed = abs(float(state.get('speed_kmh', 0.)))/3.6
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    poses, commands, travelled, k, index = [], [], 0., 0, 0
    heading0 = math.atan2(a[1], a[0])
    while index < len(segments) or speed > 1e-3:
        if k*.1 > duration:
            return None
        here = np.array([x, y])
        s = float(a @ (here-centre))
        lateral = float(n @ (here-centre))
        if index < len(segments):
            gear, s_end = segments[index]
            sign = 1. if gear == 0 else -1.
            if sign*(s-s_end) >= 0.:
                index += 1
                g, fraction, wanted = 1, 0., steer
            else:
                target = centre+(s+sign*lane_reach(STAGE_LOOKAHEAD, lateral, MAX_LANE_ANGLE))*a-here
                c, si = math.cos(yaw), math.sin(yaw)
                fraction = STAGE_SPEED_FAR if abs(s-s_end) > STAGE_SLOW_WITHIN else STAGE_SPEED
                g, wanted = gear, pursuit_steer(c*target[0]+si*target[1], -si*target[0]+c*target[1])
        else:
            g, fraction, wanted = 1, 0., steer
        requested = 1 if g == 0 else -1 if g == 2 else 0
        if requested and requested != direction and speed <= .25/3.6:
            direction = requested
        braking = requested == 0 or requested != direction
        old = speed
        speed = max(0., speed-.4) if braking else \
            max(0., speed+float(np.clip(fraction*(12. if g == 0 else 10.)/3.6-speed, -.4, .2)))
        steer += float(np.clip(wanted-steer, -.2, .2))
        ds = direction*(old+speed)*.05
        curvature = math.tan(steer*flow_oracle.MAX_STEER_RAD)/flow_oracle.WHEELBASE_M
        yaw0 = yaw
        yaw += ds*curvature
        if abs(curvature) < 1e-8:
            x += ds*math.cos(yaw0)
            y += ds*math.sin(yaw0)
        else:
            x += (math.sin(yaw)-math.sin(yaw0))/curvature
            y += (-math.cos(yaw)+math.cos(yaw0))/curvature
        travelled += abs(ds)
        poses.append((x, y, yaw))
        if k < 8 and k % 2 == 0:
            commands.append((g, fraction, wanted))
        k += 1
    while len(commands) < 4:
        commands.append((1, 0., steer))
    here = np.array([x, y])
    end = (float(a @ (here-centre)), float(n @ (here-centre)), math.atan2(math.sin(yaw-heading0), math.cos(yaw-heading0)))
    return np.asarray(poses), commands, end, travelled


LINED_LATERAL, LINED_HEADING = .15, math.radians(2.5)       # lined up with the aisle: go straight to the start point
STAGE_LOW, STAGE_HIGH = 5.35, 6.05                          # ... and stop inside this


def at_start(goal, shift=0.):
    """Where the stage stops: well inside the supervisor's handing-over range (staged: 5.0..6.3 m, 0.25 m, 4 deg) - lined
    up (LINED_*) and STAGE_LOW..STAGE_HIGH past the slot. With the stop as wide as that range a student, which cannot
    tell 3.9 from 4.2 deg, stopped just outside it and the parking model never took over (cars stood 20 s at
    4.1..6.7 deg, one at 4.96 m)."""
    _, _, _, s, lateral, heading = aisle_frame(goal)
    return STAGE_LOW-shift <= s <= STAGE_HIGH-shift and abs(lateral) <= LINED_LATERAL and abs(heading) <= LINED_HEADING


def stage_goals(goal, direction, speed=0., shift=0.):
    """Where the car is led along the aisle, from where it is and the gear it is in alone: [(gear, s_end), ...], the
    first that works is taken. A learned policy without a memory can only follow a rule without one: lined up, straight
    to the start point; else on in the gear the car is in, past the start point by the run the error needs, and back."""
    _, _, _, s, lateral, heading = aisle_frame(goal)
    target = STAGE_TARGET-shift
    if abs(lateral) <= LINED_LATERAL and abs(heading) <= LINED_HEADING:
        return [(0, target)] if s < STAGE_LOW-shift else [(2, target)] if s > STAGE_HIGH-shift else []
    run = float(np.clip(1.5+3.*abs(lateral)+5.*abs(heading), 1.8, 4.5))
    ahead, behind = (0, target+run), (2, target-run)
    # a car standing (or creeping) keeps its gear only with KEEP_GEAR_RUN or more to go: a run a few centimetres long
    # makes a label that barely moves the car, and a student between it and the other gear rocks back and forth
    keep = KEEP_GEAR_RUN if speed < KEEP_GEAR_SPEED else 0.
    if direction > 0:
        return [ahead, behind] if s < target+run-keep else [behind, ahead]
    return [behind, ahead] if s > target-run+keep else [ahead, behind]


KEEP_GEAR_RUN, KEEP_GEAR_SPEED = 1., .3      # m, m/s
REFUSED_RUN = 1.6                            # m on along the aisle while the parking model's refusal holds


def stage(goal, memory=None, state=None, mask200=None):
    """Lead the car to the start point of the reverse parking (stage_goals), one chunk at a time: pure pursuit onto the
    aisle centre line in the chosen gear, the first choice whose next STAGE_CHECK of driving touch nothing."""
    state = {} if state is None else state
    centre, a, n, s, lateral, heading = aisle_frame(goal)
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    speed = abs(float(state.get('speed_kmh', 0.)))/3.6
    # near the lot's end the start point lies as much before it as the end asks for (stage_shift; the parking model
    # parks from 4.8 m past the slot as well)
    room = aisle_room(goal, mask200)
    shift = float(np.clip(STAGE_TARGET-(room-.4), 0., .7))
    goals = stage_goals(goal, direction, speed, shift)
    reason = 'stage_plan'
    if state.get('refused'):
        # the parking model has no way into the slot from where the car stood (the supervisor's latch: until the car
        # is REFUSED_AWAY from there or a plan is taken): leave through the start point - forwards from short of it,
        # backwards from past it; rolling, on in the gear the car is in - REFUSED_RUN on along the centre line. Once
        # the latch lets go the rule above brings the car back to the start point from that side, lined up anew.
        first = (0 if direction > 0 else 2) if speed >= KEEP_GEAR_SPEED else (0 if s < STAGE_TARGET-shift else 2)
        goals = [(g, s+REFUSED_RUN if g == 0 else s-REFUSED_RUN) for g in (first, 2-first)]
        reason = 'stage_again'
    elif at_start(goal, shift):
        return [(chunk(0., 0., 1), 'staged')]
    for gear, s_end in goals:
        if gear == 0:               # ... not over the lot's end
            s_end = min(s_end, room)
            if s_end <= s+.05:
                continue
        elif s_end >= s-.05:        # ... nor back to a point the car is short of already (no move at all)
            continue
        found = drive_stage(state, centre, a, n, [(gear, s_end)])
        if found is None:
            continue
        poses, commands, _, _ = found
        if mask200 is not None and not body_free(np.asarray(mask200, bool), poses[:STAGE_CHECK]):
            continue
        return [(as_chunk(commands), reason)]
    if mask200 is not None:
        # squeezed (a parked car's nose close beside: the turn onto the centre line swings the tail into it): on
        # parallel to the aisle, in the goals' order of gears, until the pursuit is free again
        for gear in dict.fromkeys(g for g, _ in goals):
            if gear == 0 and s+1. > room:
                continue
            way = a if gear == 0 else -a
            act = chunk(pursuit_steer(*(LOOKAHEAD*way)), STAGE_SPEED_FAR, gear)
            if static_ok(act[0], act[1], state, mask200):
                return [(act, reason)]
    return [(chunk(0., 0., 1), 'stage_blocked')]


STAGE_CHECK = 25        # steps of 0.1 s


KEEP_AHEAD = float(os.environ.get('FLOW_KEEP_AHEAD', '1.2'))          # m/s faster than the walker when drawing away (distance driven per metre gained: v / 1.2)


LET_PASS_GAP = .15          # a standing car lets a walker by if its line keeps this clear of the body
OTHER_WALKER_GAP = .3       # m: no move that brings the car this near a walker other than the one it avoids
PROP_CLUSTER = 3.           # m across (and back along) the way: props this near are gone round as one
PROP_GROUP_AHEAD = 8.       # ... and this far on along it
OTHERS_AHEAD = 12.          # m past a prop within which the next props decide the side round it
PROP_ROOM_EXTRA = 5         # decisions (1 s) backed on for room once the prop detour fits
LARGE_SHIFT = 1.           # a walker this far from the side lane (on the car's own line): move aside while drawing away


def standing_clear(walker, velocity, state, whole_pass=False):
    """True if the car, stopping now, stays LET_PASS_GAP clear of the walker's straight line for 4 s: it can just
    wait while the walker goes by beside it (test: a detour given up 0.15 m short sent the car 12 m forwards).
    Only from (nearly) standing: a car drawing away would count its braking distance and stop-start forever.
    whole_pass: until the walker is past the car, not 4 s (a walker 12 m ahead on a line through the car was
    'clear' for 4 s, the car stood 3.4 s, then had no room left to back aside before the lot's end)."""
    if float(state.get('speed_kmh', 0.)) > 1. and not (LET_PASS_MOVING and whole_pass):
        return False        # (whole_pass from a rolling car: where it comes to rest is where it then stands - no flapping)
    actions, gears = np.zeros((4, 2)), np.ones(4, np.int64)
    poses = flow_oracle.rollout(actions, gears, state, 'brake')
    times = (np.arange(len(poses))+1)*flow_oracle.DT
    if whole_pass:
        speed = max(.2, float(np.hypot(*velocity)))
        until = min(40., (float(np.hypot(*walker))+2*HALF_LENGTH+2.)/speed)
        more = np.arange(times[-1]+.2, until, .2)
        if len(more):
            poses = np.concatenate((poses, np.repeat(poses[-1:], len(more), axis=0)))
            times = np.concatenate((times, more))
    walkers = np.zeros((len(poses), 1, 6))
    walkers[:, 0, 0:2] = walker+np.outer(times, velocity)
    walkers[:, 0, 2] = 1.
    walkers[:, 0, 4:6] = WALKER_RADIUS
    return float(flow_oracle.sat_gaps(poses, np.zeros(len(poses)), walkers).min()) >= LET_PASS_GAP


PROP_CLEARANCE = (.25, .15, .25, .2)    # pass, lane margin, start gap, running gap for a prop (it stays put)
# (with .12 the car clipped a mailbox: the gap check's body is 2.35 x 1.0 m half extents, CARLA's model 3 is
# 2.40 x 1.08 - a predicted 0.12 m was 0.04 m and the front corner of the car, still turning onto the lane, touched
# it); lane margin .15 as for walkers (aimed at the start gap exactly, the car lagged the lane and the running gap
# fell to .09 < .12, the detour was dropped every 1.6 s); the worker's dynamic check rejects a chunk within .12 m of
# a track, props included
PROP_LOOK = 16.             # props this far ahead along the aisle, in the car's lane, are gone round


def prop_ahead(props, goal, direction, going_round=False, memory=None):
    """The nearest prop on the car's way along the aisle (in its lane: closer across the aisle than the car's half
    width + its size + PASS_CLEARANCE): ((centre, half size), the way as a car-frame unit vector, gear), or None.
    The way is forwards, or backwards when the car is past the start point and going back to it. going_round (a
    prop detour in progress): the prop stays the one gone round until it is behind the car's far end."""
    if not props:
        return None
    centre, a, n, s, _, _ = aisle_frame(goal)
    back = s > STAGE_MAX
    travel = -a if back else a

    def in_aisle(p):            # where the prop is along / across the aisle: the same from decision to decision
        return np.array([float(a @ (p-centre)), float(n @ (p-centre))])

    best = None
    target = None if memory is None else memory.get('prop_target')
    if going_round and target is not None:
        # the prop being gone round stays the one - the nearest to its remembered aisle position (with the nearest
        # prop ahead taken instead, one beside the way, the plan round that hit the parked cars across, the detour was
        # dropped, the next decision took the first prop again, and the car went forwards and backwards every 0.2 s)
        for p, half in props:
            ahead = float(travel @ p)
            gap = float(np.linalg.norm(in_aisle(p)-np.asarray(target)))
            if gap < .6 and -(HALF_LENGTH+half+DETOUR_EXTRA) < ahead < PROP_LOOK and (best is None or gap < best[0]):
                best = (gap, (p, half))
    else:
        for p, half in props:
            ahead = float(travel @ p)
            across = float(n @ p)
            room = HALF_WIDTH+half+PROP_CLEARANCE[0]
            # in the car's lane, or on the aisle centre line the stage leads the car onto (a bin 1.05 m off
            # the centre line, the car 2.2 m off it - not in its lane, so stage; stage steered for the line, saw the
            # bin and braked, at rest it set off again: the Flow learned to stand there for 6.6 s)
            in_lane = abs(across) < room or (not going_round and abs(in_aisle(p)[1]) < room)
            if (0. < ahead < PROP_LOOK and in_lane) or (going_round and -(HALF_LENGTH+half+DETOUR_EXTRA) < ahead < PROP_LOOK):
                if best is None or ahead < best[0]:
                    best = (ahead, (p, half))
    if best is None:
        return None
    if memory is not None:
        memory['prop_target'] = in_aisle(best[1][0]).tolist()
    return best[1], travel, 2 if back else 0


def walker_gap(actions, gears, state, walker, velocity):
    """Smallest gap (m) between the body and a walker on its straight line over the chunk and 0.5 s of braking."""
    poses = flow_oracle.rollout(actions, gears, state, 'brake')[:CHECK_STEPS]
    times = (np.arange(len(poses))+1)*flow_oracle.DT
    walkers = np.zeros((len(poses), 1, 6))
    walkers[:, 0, 0:2] = np.asarray(walker, float)+np.outer(times, velocity)
    walkers[:, 0, 2] = 1.
    walkers[:, 0, 4:6] = WALKER_RADIUS
    return float(flow_oracle.sat_gaps(poses, np.zeros(len(poses)), walkers).min())


def keep_ahead_of(vx, vy, gear):
    """Speed fraction that draws away from a walker KEEP_AHEAD faster than it walks: room for a
    detour opens soon, without running far (test: 9 km/h ran the car to the lot's end)."""
    return float(np.clip((math.hypot(vx, vy)+KEEP_AHEAD)/((12. if gear == 0 else 10.)/3.6), .3, BACK_SPEED))


def chunk(steer, speed, gear):
    return np.array([[steer, speed if gear != 1 else 0.]]*4, np.float32), np.full(4, gear, np.int64)


ESCAPE_DEPTH, ESCAPE_SLACK = .15, .02


def body_depth(mask200, poses):
    """How deep the occupied mask cells reach into the car body box at each pose, m (0: none inside)."""
    points = occupied_points(np.asarray(mask200, bool))
    poses = np.atleast_2d(np.asarray(poses, float))[:, :3]        # rollout rows carry more than x, y, yaw
    if not len(points) or not len(poses):
        return np.zeros(len(poses))
    reach = math.hypot(HALF_LENGTH, HALF_WIDTH)+.1
    near = (points[:, 0] > poses[:, 0].min()-reach) & (points[:, 0] < poses[:, 0].max()+reach) &         (points[:, 1] > poses[:, 1].min()-reach) & (points[:, 1] < poses[:, 1].max()+reach)
    points = points[near]
    if not len(points):
        return np.zeros(len(poses))
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    dx, dy = points[None, :, 0]-poses[:, 0, None], points[None, :, 1]-poses[:, 1, None]
    depth = np.minimum(HALF_LENGTH-np.abs(c*dx+s*dy), HALF_WIDTH-np.abs(-s*dx+c*dy))
    return np.clip(depth, 0., None).max(1)


def static_ok(actions, gears, state, mask200):
    """The chunk and 0.5 s of braking, through the vehicle model, keep the body off every occupied cell of the
    0.1 m mask (the 64-cell grid of the Oracle swelled a prop by up to 0.3 m and refused the detours past it).
    A car that stands with cells inside its body box already (the box is the body rounded up; it stopped some cm
    into the painted box of a prop beside it) may move where they come no deeper: without this every chunk failed
    there, the rule said wait and the student stood for good."""
    poses = flow_oracle.rollout(actions, gears, state, 'brake')[:CHECK_STEPS]
    if body_free(mask200, poses, every=1):
        return True
    start = float(body_depth(mask200, np.zeros((1, 3)))[0])
    if not 0. < start <= ESCAPE_DEPTH or int(np.asarray(gears)[0]) == 1:
        return False
    return float(body_depth(mask200, poses).max()) <= start+ESCAPE_SLACK


def decide(state, mask200, actors, goal, memory=None):
    """(actions [4, 2], gears [4], reason) for this decision. memory: a dict kept by the caller per car and
    intervention (a detour in progress)."""
    memory = {} if memory is None else memory
    mask200 = np.asarray(mask200, bool)
    direction = 1 if int(state.get('control_direction', 1)) > 0 else -1
    base_steer = float(state.get('base_steer_normalized', 0.))
    choices = []
    worst = None
    props = []
    moving_walkers = []         # every walker, also those walking away or passing beside (others_ok below)
    for actor in actors:
        if actor.get('static'):
            props.append((np.asarray(actor['positions'][0], float), float(actor.get('half_length', .5))))
            continue
        (x, y), (vx, vy) = walker_state(actor)
        speed = math.hypot(vx, vy)
        if speed < .2:
            continue
        moving_walkers.append((x, y, vx, vy))
        along = abs(vx) >= abs(vy)
        if along:
            approaching = (x > -HALF_LENGTH and vx < 0) or (x < HALF_LENGTH and vx > 0)
            # the aisle is the walker's line (the car may stand at an angle to it): offsets across that line
            d = np.array([vx, vy])/speed
            n = np.array([-d[1], d[0]])
            offset = -float(n @ np.array([x, y]))         # the car's centre from the walker's line
            # the car may stand at an angle to the aisle (backing aside turns it): its half extent across the
            # walker's line then grows towards a corner
            angle = abs(math.atan2(d[1], d[0])) % math.pi
            angle = min(angle, math.pi-angle)
            needed = HALF_WIDTH*math.cos(angle)+HALF_LENGTH*math.sin(angle)+WALKER_RADIUS+PASS_CLEARANCE
            if not approaching or abs(offset) >= needed+.4:
                continue        # moving away, or passing well to the side
            ahead = vx < 0          # walking towards the rear: it comes from the front (beside the car as well)
            gap = abs(x)-HALF_LENGTH-WALKER_RADIUS
            item = ('along', gap, x, y, vx, vy, ahead, d, n, offset, needed)
        else:
            # crossing: its line is x (car frame); it comes towards the car when y and vy have opposite signs
            if y*vy >= 0 and abs(y) > HALF_WIDTH:
                continue        # walking away
            if x < -HALF_LENGTH-.8:
                continue        # behind the car
            item = ('cross', abs(y)-HALF_WIDTH-WALKER_RADIUS, x, y, vx, vy)
        if worst is None or item[1] < worst[1]:
            worst = item
    if worst is None or worst[0] != 'along' or not worst[6]:
        memory.pop('aside', None)         # no walker coming at the front: the side of the backing aside is free again
    if (worst is None or worst[0] != 'along') and memory.get('plan', {}).get('key', 'walker') == 'walker':
        memory.pop('plan', None)          # no walker coming along the aisle any more: the detour is over
    # a walker coming from behind while the car goes forwards (to the start point of the reverse parking): a prop
    # ahead is gone round first (else this branch leads the car to the start point blind to the prop, the plan
    # there is blocked, the Flow hands back and the parking planner, which does not know the props, drives into it)
    behind = worst is not None and worst[0] == 'along' and not worst[6] and stage_gear(goal) != 2 and direction > 0
    blocking = None if worst is not None and not behind else \
        prop_ahead(props, goal, direction, memory.get("plan", {}).get("key") == "prop", memory)
    if blocking is None and memory.get('plan', {}).get('key', 'walker') != 'walker':
        memory.pop('plan', None)          # the prop is behind: that detour is over
    if blocking is None:
        memory.pop('prop_struck', None)
        memory.pop('prop_room', None)
        memory.pop('prop_group', None)
    if blocking is not None:
        # a prop on the way along the aisle (the Flow does the static detours too): the same lane
        # change as round a walker - slightly out, past it, back parallel - forwards, or backwards if the car is
        # going back to the start point
        (p, half), travel, gear = blocking
        # the props on the way within PROP_GROUP_AHEAD after this one are gone round as one box, one lane past all
        # (two cones 0.6 m apart across: the detour round the first brushed the second; a cone and 3.7 m on a bin on
        # the same side: the lane round the cone ran into the bin, back / detour every 1.5 s)
        side_n = np.array([-travel[1], travel[0]])
        a0 = float(travel @ p)
        # the same group from either end of it, and the detour held until its last prop is behind the car (a detour
        # that ended past the first drew the car back to the centre line before the second, handed back, and the
        # parking planner, which does not know the props, drove into it)
        # ... only those in the car's lane (one at the parked cars' bumpers, 1.9 m off the car's line and 4.5 m before
        # the one in the way, made the box start 1 m ahead of the car - back for room to the lot's end and back / detour
        # for 60 s); the group is kept as it was when the detour set off (the car leaves its lane on the way round)
        g_centre, g_a, g_n, _, _, _ = aisle_frame(goal)

        def in_aisle(q):
            return np.array([float(g_a @ (np.asarray(q, float)-g_centre)), float(g_n @ (np.asarray(q, float)-g_centre))])

        cluster = []
        if memory.get('plan', {}).get('key') == 'prop' and memory.get('prop_group'):
            cluster = [q for q in props if any(float(np.linalg.norm(in_aisle(q[0])-np.asarray(k))) < .4
                                               for k in memory['prop_group'])]
        if not cluster:
            cluster = [q for q in props if abs(float(travel @ np.asarray(q[0]))-a0) < PROP_GROUP_AHEAD
                       and (q[0] is p or abs(float(side_n @ np.asarray(q[0]))) < HALF_WIDTH+q[1]+PROP_CLEARANCE[0]
                            + PROP_CLEARANCE[1])]
            memory['prop_group'] = [in_aisle(q[0]).tolist() for q in cluster]
        extent = None
        if len(cluster) > 1:
            last = np.asarray(max(cluster, key=lambda q: float(travel @ np.asarray(q[0])))[0], float)
            memory['prop_target'] = in_aisle(last).tolist()
            lo_a = min(float(travel @ np.asarray(q[0]))-q[1] for q in cluster)
            hi_a = max(float(travel @ np.asarray(q[0]))+q[1] for q in cluster)
            lo_c = min(float(side_n @ np.asarray(q[0]))-q[1] for q in cluster)
            hi_c = max(float(side_n @ np.asarray(q[0]))+q[1] for q in cluster)
            p = travel*(lo_a+hi_a)/2+side_n*(lo_c+hi_c)/2
            extent = ((hi_a-lo_a)/2, (hi_c-lo_c)/2)
            half = min(extent)
        under_way = memory.get('plan') if memory.get('plan', {}).get('key') == 'prop' else None
        struck = memory.setdefault('prop_struck', [])
        plan = detour(p, -travel*1e-3, mask200, state, memory, gear=gear, radius=half, key='prop',
                      clearance=PROP_CLEARANCE, others=[q for q in props if all(q is not k for k in cluster)],
                      extent=extent, centre_across=float(side_n @ g_centre), struck=tuple(struck))
        if plan is None and under_way is not None and float(travel @ p) > 0.:
            # a detour under way given up before the prop: that side is not taken again (both given up: anew)
            if under_way['side'] not in struck:
                struck.append(under_way['side'])
            if len(struck) >= 2:
                del struck[:]
        moves = []
        rolling = float(state.get('speed_kmh', 0.)) > .25
        if memory.get('prop_stopping') and not rolling:
            memory.pop('prop_stopping')
        room = memory.get('prop_room')
        if plan is not None and room is not None and float(travel @ p) > 0. and not memory.get('prop_stopping'):
            # backing for room and the detour just fits: back on a little (PROP_ROOM_EXTRA decisions) so it still
            # fits once the car sets off (a detour that fitted at rest and not 0.3 m on gave back / detour every second
            # for 27 s)
            room = PROP_ROOM_EXTRA if room == 'backing' else room-1
            memory['prop_room'] = room if room > 0 else None
            if room > 0:
                plan = None
        if memory.get('prop_stopping'):
            moves.append((chunk(0., 0., 1), 'prop_stop_to_turn'))     # the stop is carried through to rest
        elif plan is not None:
            actions, gears, side = plan
            if direction != (1 if gear == 0 else -1) and rolling:
                memory['prop_stopping'] = True
                # still rolling the other way (backing for room): stop first, then set off on the detour from rest
                # (else detour / back-for-room every 0.2 s holds the car at -0.2 m/s)
                moves.append((chunk(0., 0., 1), 'prop_stop_to_turn'))
            else:
                moves.append(((actions, gears), 'prop_detour_{}'.format(side)))
        elif float(travel @ p) > 0.:
            # too close to change lanes before it: back along the aisle for room, then go round - onto the lane of
            # the side left to it where the other is barred (detour: memory['prop_lane']), else straight
            lane = memory.get('prop_lane')
            if lane is not None and abs(lane) >= .3:
                point = -lane_reach(LOOKAHEAD, lane)*travel+lane*side_n
                moves.append((chunk(pursuit_steer(*point), STAGE_SPEED, 2 if gear == 0 else 0),
                              'prop_back_for_room_{}'.format('right' if lane*side_n[1] > 0 else 'left')))
            moves.append((chunk(pursuit_steer(*(-LOOKAHEAD*travel)), STAGE_SPEED, 2 if gear == 0 else 0),
                          'prop_back_for_room'))
            if not isinstance(memory.get('prop_room'), int):
                memory['prop_room'] = 'backing'
        else:
            # beside or behind it with no detour left (the rest of it needs more room off the prop than there is): on
            # along the aisle while clear of it (2.6 m past a barrel, its rear corner 0.2 m off it, the car went
            # detour / wait every 0.2 s for 20 s)
            act = chunk(pursuit_steer(*(LOOKAHEAD*travel)), STAGE_SPEED, gear)
            if walker_gap(act[0], act[1], state, p, (0., 0.)) >= .05:
                moves.append((act, 'prop_pass_on'))
            else:
                # ... and too close to pass on: back straight for room as before it, then round it (a car that had gone
                # on where the rule said back stood beside the prop and the rule said wait for good - nothing a student
                # could learn the way out from)
                moves.append((chunk(pursuit_steer(*(-LOOKAHEAD*travel)), STAGE_SPEED, 2 if gear == 0 else 0),
                              'prop_back_for_room'))
                if not isinstance(memory.get('prop_room'), int):
                    memory['prop_room'] = 'backing'
        if behind:
            # ... clear of the walker coming from behind (on its straight line), else stand
            _, _, x, y, vx, vy = worst[:6]
            moves = [(m, r) for m, r in moves if walker_gap(m[0], m[1], state, (x, y), (vx, vy)) >= DETOUR_GAP]
        choices += moves
        choices.append((chunk(0., 0., 1), 'prop_wait'))
    elif worst is None:
        # no walker in the way: bring the car to where parking starts (the hand-back to the parking planner is hard
        # from wherever the avoidance leaves the car)
        choices += stage(goal, memory, state, mask200)
    elif worst[0] == 'cross':
        _, gap, x, y, vx, vy = worst
        if x >= HALF_LENGTH+.8:
            choices.append((chunk(0., 0., 1), 'cross_ahead_wait'))
        elif x >= 0.:
            # it would walk into the front half of the car's side: back off until the front is 1 m behind its
            # line, then wait for it to pass
            choices.append((chunk(0., BACK_SPEED, 2), 'cross_side_back_off'))
            choices.append((chunk(0., 0., 1), 'cross_side_wait'))
        else:
            # into the rear half: the line is left behind sooner forwards
            choices.append((chunk(0., BACK_SPEED*.8, 0), 'cross_side_pull_ahead'))
            choices.append((chunk(0., 0., 1), 'cross_side_wait'))
    else:
        _, gap, x, y, vx, vy, ahead, d, n, offset, needed = worst
        if not ahead:
            # coming from behind along the aisle. If the car has to go back (past the start point of the reverse
            # parking, or reversing): the mirror of the forward detour - backwards with a slight turn onto a lane
            # beside its line, past it, back parallel to the aisle; none safe yet: straight
            # forwards along the aisle, away from it. Else lead on to the start point and wait there until it has
            # passed - the half-circle back would cross its way.
            if stage_gear(goal) == 2 or direction < 0:
                plan = detour(np.array([x, y]), np.array([vx, vy]), mask200, state, memory, gear=2)
                if plan is not None:
                    actions, gears, side = plan
                    choices.append(((actions, gears), 'behind_detour_back_{}'.format(side)))
                elif standing_clear(np.array([x, y]), np.array([vx, vy]), state):
                    choices.append((chunk(0., 0., 1), 'behind_let_pass'))
                # no backward detour yet: straight forwards along the aisle, away from it, only until the backward
                # detour opens (no need to be on a side lane first)
                back = -np.array([vx, vy])/math.hypot(vx, vy)        # the car's way back, towards the walker
                # ... unless the walker is on the car's own line (the half-circle back turned the car onto it):
                # a shift of a metre or more takes long at 15 degrees, so move aside on the way forwards then
                m_b = np.array([-back[1], back[0]])
                l_w = float(m_b @ np.array([x, y]))
                needed = HALF_WIDTH+WALKER_RADIUS+PASS_CLEARANCE+LANE_MARGIN
                # ... any shift of 0.1 m or more (the walker 1.3 m off the car's line, a 0.7 m shift away left out as
                # small: the car drew away straight for 15 m into the lot's end and the walker walked into it)
                lanes = []
                for side in (1., -1.):
                    lane = 0. if side*(l_w+side*needed) < 0 else l_w+side*needed
                    # 3 m of free lane is enough to step aside where the lot ends within 6 m (8.6 m to the lot's end,
                    # the 6 m lane check failed, the car drew away straight into the end)
                    if abs(lane) >= .1 and (corridor_free(mask200, *(lane*m_b), back)
                                            or corridor_free(mask200, *(lane*m_b), back, reach=3.)):
                        lanes.append((abs(lane), lane))
                if lanes:
                    lane = min(lanes)[1]
                    point = -lane_reach(LOOKAHEAD, lane)*back+lane*m_b
                    choices.append((chunk(pursuit_steer(*point), keep_ahead_of(vx, vy, 0), 0), 'behind_shift_aside_forward'))
                choices.append((chunk(pursuit_steer(*(LOOKAHEAD*-back)), keep_ahead_of(vx, vy, 0), 0),
                                'behind_forward_straight'))
            elif abs(offset) < needed and not standing_clear(np.array([x, y]), np.array([vx, vy]), state):
                # its straight line runs through the car (a car standing at the start point is walked into by a
                # non-yielding walker from behind): forwards along the aisle, away from it, onto a lane beside its line
                # on the way if there is room
                fwd = np.array([vx, vy])/math.hypot(vx, vy)
                m_f = np.array([-fwd[1], fwd[0]])
                l_w = float(m_f @ np.array([x, y]))
                shift = HALF_WIDTH+WALKER_RADIUS+PASS_CLEARANCE+LANE_MARGIN
                lanes = []
                for side in (1., -1.):
                    lane = l_w+side*shift
                    lane = 0. if side*lane < 0 else lane
                    if corridor_free(mask200, *(lane*m_f), fwd):
                        lanes.append((abs(lane), lane))
                v_now = abs(float(state.get('speed_kmh', 0.)))/3.6       # not over the lot's end: room to stop before it
                ahead_room = aisle_room(goal, mask200)-aisle_frame(goal)[3] >= .5+.4*v_now+v_now*v_now/5.
                if ahead_room and lanes and abs(min(lanes)[1]) >= .1:
                    lane = min(lanes)[1]
                    point = lane_reach(LOOKAHEAD, lane)*fwd+lane*m_f
                    choices.append((chunk(pursuit_steer(*point), keep_ahead_of(vx, vy, 0), 0), 'behind_wait_shift_forward'))
                if ahead_room:
                    choices.append((chunk(pursuit_steer(*(LOOKAHEAD*fwd)), keep_ahead_of(vx, vy, 0), 0),
                                    'behind_wait_forward_away'))
            elif not staged(goal):
                choices += stage(goal, memory, state, mask200)[:1]
            choices.append((chunk(0., 0., 1), 'along_behind_wait'))
        else:
            if direction < 0 and gap > .8 and goal[0] < 0. and math.hypot(goal[0], goal[1]) < 7.:
                # reversing into the slot (just behind) while it comes at the front: already moving away from it
                choices.append((chunk(base_steer, CARRY_SPEED, 2), 'along_keep_reversing'))
            plan = detour(np.array([x, y]), np.array([vx, vy]), mask200, state, memory, gear=0)
            if plan is not None:
                # a safe forward detour: slightly out to the side, past the walker, back parallel to the aisle
                actions, gears, side = plan
                choices.append(((actions, gears), 'along_detour_{}'.format(side)))
            elif standing_clear(np.array([x, y]), np.array([vx, vy]), state, whole_pass=True):
                choices.append((chunk(0., 0., 1), 'along_let_pass'))
            # none yet: back along the aisle and onto the side lane on the way (straight back, the forward
            # detour never opened - stopping and setting off ate the gap - and the car backed 19 m for a 0.6 m
            # shift); once on it, wait there and let the walker by. No side lane with room: straight back.
            way = -np.array([vx, vy])/math.hypot(vx, vy)
            m_f = np.array([-way[1], way[0]])
            l_w = float(m_f @ np.array([x, y]))
            needed = HALF_WIDTH+WALKER_RADIUS+PASS_CLEARANCE+LANE_MARGIN
            lanes = []
            # the full clearance first, then the least that still lets the walker by a standing car (a long parked car's
            # nose closed the full-clearance lane for 5 m, the car backed straight past it and the lot's end came before
            # it was aside; 0.25 m closer to the walker's line the lane was free)
            for side, margin in ((1., needed), (-1., needed), (1., HALF_WIDTH+WALKER_RADIUS+LET_PASS_GAP+.05),
                                 (-1., HALF_WIDTH+WALKER_RADIUS+LET_PASS_GAP+.05)):
                if lanes and margin < needed:
                    break
                lane = l_w+side*margin
                lane = 0. if side*lane < 0 else lane
                # 3 m of free lane where the lot ends within 6 m behind (8.4 m to the end, the 6 m check failed, the car
                # backed straight into the end and the walker walked into it); only the lane from the car backwards -
                # the chunk itself is checked against the map (static_ok) - not what is ahead of it (a prop beside the
                # car's front on that side, the car backed straight for 2.2 s before it turned aside and the lot's end
                # came first)
                if corridor_free(mask200, *(lane*m_f), way, ahead=0.) or                         corridor_free(mask200, *(lane*m_f), way, reach=3., ahead=0.):
                    lanes.append((abs(lane), lane))
            if lanes and x < HALF_LENGTH:
                lanes = []          # abreast of the car: no backing (below)
            if lanes:
                # the side once taken is kept (a walker dead on the car's line: left for 0.8 s, then right, and the
                # lot's end came before the car was aside)
                kept = [q for q in lanes if memory.get('aside') and q[1]*memory['aside'] > 0]
                lane = min(kept or lanes)[1]
                if abs(lane) >= .1:
                    memory['aside'] = math.copysign(1., lane)
                if abs(lane) < .1:
                    choices.append((chunk(0., 0., 1), 'along_wait_aside'))
                else:
                    point = -lane_reach(LOOKAHEAD, lane)*way+lane*m_f
                    # named by the side the lane lies on in the car's frame (y to the right): back_left / back_right
                    # intents, not back_away - one name for both sides left the student backing straight (the walker
                    # followed it to the lot's end)
                    choices.append((chunk(pursuit_steer(*point), keep_ahead_of(vx, vy, 2), 2),
                                    'along_back_aside_{}'.format('right' if lane*m_f[1] > 0 else 'left')))
            if x < HALF_LENGTH:
                # abreast of the car (backing there - braking, then reversing with steer - swung the
                # nose into the walker beside it): on ahead straight if that keeps the body no nearer than standing
                # does, else stand
                act = chunk(0., PASS_SPEED, 0)
                if walker_gap(act[0], act[1], state, (x, y), (vx, vy)) >= \
                        walker_gap(*chunk(0., 0., 1), state, (x, y), (vx, vy)):
                    choices.append((act, 'along_pass_on'))
                choices.append((chunk(0., 0., 1), 'along_let_pass'))
            else:
                choices.append((chunk(pursuit_steer(*(-LOOKAHEAD*way)), keep_ahead_of(vx, vy, 2), 2), 'along_back_straight'))
                choices.append((chunk(0., keep_ahead_of(vx, vy, 2), 2), 'along_back_straight'))
    choices.append((chunk(0., 0., 1), 'stop'))

    def others_ok(actions, gears):
        # no move towards another walker than the one the manoeuvre is about (backing away from
        # a second walker ahead at 2.3 m/s the car ran into the first, which had just passed and walked on at
        # 1.25 m/s behind it - walkers walking away were not looked at)
        for x, y, vx, vy in moving_walkers:
            if worst is not None and x == worst[2] and y == worst[3]:
                continue
            gap = walker_gap(actions, gears, state, (x, y), (vx, vy))
            if gap < OTHER_WALKER_GAP and gap < walker_gap(*chunk(0., 0., 1), state, (x, y), (vx, vy))-.02:
                return False
        return True

    v_now = abs(float(state.get('speed_kmh', 0.)))/3.6
    room_back = back_room(goal, mask200)

    def lot_ok(gears):
        # not backwards over the lot's end: room to stop before it (a car rolling forwards has none to lose yet)
        return int(gears[0]) != 2 or room_back >= .2+((.4*v_now+v_now*v_now/5.) if direction < 0 else 0.)

    for (actions, gears), reason in choices:
        if gears[0] == 1 or (lot_ok(gears) and static_ok(actions, gears, state, mask200) and others_ok(actions, gears)):
            return actions, gears, reason
    return choices[-1][0][0], choices[-1][0][1], 'stop'
