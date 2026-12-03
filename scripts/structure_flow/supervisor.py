"""The supervisor on the car's side (CARLA client, Python 3.7): who drives, the parking model's plan or the
avoidance Flow, and the Flow's commands as vehicle control.

Every 0.2 s (DECISION_TICKS at 30 Hz) FlowDriver
  perceive()  sends the 6 camera images and the car's forecast along the parking plan (relevance.forecast_path: its
              centre for 3 s every 0.1 s) to the server (system_server.py) and gets the arbiter's two probabilities;
  update()    turns them into the hand-over: the Flow takes over at ARBITER_ON, a conflict lasts while above
              ARBITER_OFF, the Flow lets go 0.6 s after the last one (gate_clear_s) - and then leads the car on to
              where the reverse parking starts (staged(), at most STAGE_SECONDS) before the parking model drives
              again; after a hand-back props do not call the Flow back for REENTRY_QUIET_S (walkers do). While the
              Flow drives, one decision of the server per step;
  control()   the Flow's [steer, speed gate, direction] as a VehicleControl (direction changes only at rest).
The rule the arbiter learned from (relevance.RelevanceGate on the simulator's walkers and props) still runs beside
it: its verdict goes into the log of every decision step (gate_log), not into the driving.
For the safety check on the simulator's objects the decision message also carries the static mask painted from the
parked cars, props and poles, and the walkers' true way of the next seconds.
"""
import json
import math
import os
import time
from multiprocessing.connection import Client

import numpy as np

import relevance

GATE_CONFIG = dict(gate_horizon_s=3., gate_sample_dt_s=.1, gate_margin_m=.25, gate_clear_s=.6, gate_track_max_age_s=.6,
                   gate_vehicle_motion_m=.45, gate_vehicle_speed_mps=.55, k4_forward_kmh=12., k4_reverse_kmh=10.)
# vehicle.tesla.model3 as the Flow runtime describes it (live_cvt_hybrid_astar.VehicleConfig), frame of the actor
SPECS = dict(half_length=4.7917795/2, half_width=2.16345/2, rear_axle_to_center=1.41563697, rear_axle_lateral_offset=0.)
DECISION_TICKS = 6          # 0.2 s at 30 Hz, the Flow's action step
EPISODE_SECONDS = 90.       # the worker's elapsed-fraction scale (five_scenario_contract episode_timeout_s)
AISLE_FROM_SLOT = 5.45      # slot centre to aisle centre line (the lot's geometry)
STAGE_PAST, STAGE_MAX, STAGE_LATERAL, STAGE_HEADING = (float(v) for v in os.environ.get('FPS_STAGE', '5.0,6.3,0.25,4').split(','))     # safety.py
STAGE_SECONDS = 25.
HANDBACK_ON_STOP = os.environ.get('FLOW_HANDBACK', '') == 'stop'
# FLOW_SWITCH=arbiter: who drives is the arbiter's answer alone - the Flow while the plan's way is blocked or the parking
# model is not ready to take the car from here (its third output), the parking model else. No staged box, no call back
# after two plans without a way in, no look at the start pose, no limit on the staging time.
SWITCH_ARBITER = os.environ.get('FLOW_SWITCH', 'arbiter') == 'arbiter'
# ablations (2026-11-30): FLOW_RISK=rule - the rule's gate verdict (a conflict: 1, none: 0) in place of the learned
# arbiter's walker and prop probabilities, all else (its timing, the hand-over) as the system's;
# FLOW_GATE_WALKERS=perceived - the gate sees the people of the perception (seen_walkers), not the simulator's walkers
RISK_RULE = os.environ.get('FLOW_RISK', '') == 'rule'
# FPS_YIELD=1 (the comparison "parking model + yield rule", 2026-12-03): no avoidance policy - while the rule on the
# perception (system_server.yield_rule: a perceived person or prop in the plan's way within 3 s) holds, the car stands;
# gate_clear_s after it lets go, the parking model plans again from where the car is and drives on
YIELD = os.environ.get('FPS_YIELD', '') == '1'
GATE_PERCEIVED = os.environ.get('FLOW_GATE_WALKERS', '') == 'perceived'
READY_ON, READY_OFF = (float(v) for v in os.environ.get('FLOW_READY', '0.4,0.1').split(','))
# collection with the arbiter's switching: FLOW_DWELL=LO,HI - the hand-over at the start box is the rule's (the driver's
# chunk is a stop inside the staged box) after the car has stood there LO..HI s (the arbiter's rows of that state)
DWELL = tuple(float(v) for v in os.environ['FLOW_DWELL'].split(',')) if os.environ.get('FLOW_DWELL') else None
# FLOW_HANDOVER=plan (with FLOW_SWITCH=arbiter): the parking model is asked while the Flow drives (drive.py) and gets
# the car when the Flow has arrived, its latest answer is a plan, the way is not blocked and the car stands inside
# HANDOVER_NET - the arbiter's `ready` output is not read
HANDOVER_PLAN = os.environ.get('FLOW_HANDOVER', 'plan') == 'plan'
# m past the slot from .. to, m off the aisle line, deg - or no net at all (the default)
HANDOVER_NET = tuple(float(v) for v in os.environ.get('FLOW_HANDOVER_NET', '4.5,7.5,0.6,10').split(',')) if os.environ.get('FLOW_HANDOVER_NET', '4.5,7.5,0.6,10') else None
HANDOVER_STAND = os.environ.get('FLOW_HANDOVER_STAND', '1') == '1'
OFFER_FRESH, OFFERS_LOST = 1., 3        # s a plan offered stays good; answers without a way in until `refused`
REFUSED_NEAR = (.3, 1.)     # m, deg: the car still stands where the parking model had no way in (the arbiter reads it)
REFUSED_AWAY = 1.           # m from there until the Flow's `refused` input lets go
ARBITER_ON, ARBITER_OFF = .5, .3     # the learned arbiter (bev_arbiter.py): in above ON, a conflict still above OFF
REENTRY_QUIET_S = 3.        # after a hand-back props do not call the Flow back for this long (walkers do)
FRONT_CLEAR = dict(trigger_m=5.5, wait_s=.6, stopped_kmh=.5)
LOT_BOUND = (264., 304., -247., -178.)     # x_min, x_max, y_min, y_max (scene_server.BOUND, y_min 6 m past the lot's
                                           # end: the DDP evaluator's starts stand on the walkway there): beyond it is
#                                            vegetation and kerb, painted into the static mask


def to_local(transform, x, y, vx=0., vy=0.):
    """World point and velocity into the actor frame (x forward, y right, CARLA's)."""
    yaw = math.radians(transform.rotation.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x-transform.location.x, y-transform.location.y
    return c*dx+s*dy, -s*dx+c*dy, c*vx+s*vy, -s*vx+c*vy


class FlowDriver:
    """Hand-over, observation and control around one connection to the system server."""

    def __init__(self, port, authkey, hand_back_at_start=True):
        self.hand_back_at_start = hand_back_at_start
        self.link = Client(('127.0.0.1', port), authkey=authkey.encode())
        self.link.send(dict(cmd='ping'))
        self.status = self.link.recv()
        if not self.status.get('ok'):
            raise RuntimeError('Flow worker: {}'.format(self.status))
        # a collection server with the perception in the loop (system_server.py --perceive) wants the cameras
        self.perceives = bool(self.status.get('perceive'))
        # what the server's safety check reads: only 'truth' (a comparison) is sent the simulator's objects
        self.truth = self.status.get('screen') == 'truth'
        self.labels = bool(self.status.get('labels'))       # training: the teacher's labels are made from the simulator
        # the decision of one step takes effect at the next one: the 0.2 s it takes to compute
        self.late = float(self.status.get('latency', 0.)) > 0.
        # ... and one with the learned arbiter (--arbiter) gives its verdict with the perception's reply
        self.arbitrates = bool(self.status.get('arbiter'))

    def begin(self, goal, statics, props=()):
        """New episode: goal (x, y, yaw rad), the static boxes [x, y, yaw rad, length, width] (the props among them)
        and the props alone (same rows)."""
        self.goal, self.statics = goal, np.asarray(statics, float).reshape(-1, 5)
        self.props = [list(map(float, p)) for p in props]
        self.gate = relevance.RelevanceGate(dict(GATE_CONFIG), SPECS)
        self.active, self.started, self.flowing = False, False, False
        self.clear_since = None
        self.hand_back = False
        self.quiet_until = -1.
        self.action, self.direction, self.steer = None, 1, 0.
        self.decisions = self.activations = 0
        self.active_ticks = 0
        self.unsafe = 0
        self.poses = []             # the car's pose at the last decision steps (0.2 s apart), newest last
        self.viewed = False
        self.map, self.seen_walkers = None, []
        self.pending, self.hows, self.seconds = (False, None), {}, []
        self.restage, self.restages = False, 0
        self.dwell_until, self.given, self.dwells = None, False, 0
        self.arrived, self.offer, self.offer_lost, self.offers = False, None, 0, [0, 0]
        self.refused_pose, self.refused_left, self.refused_real, self.ready = None, True, False, True
        self.how = None
        self.gate_log = None        # the gate's verdict of the latest decision step (drive keeps it per frame)
        self.arbiter_p, self.arbiter_active, self.arbiter_clear = None, False, None
        self.rule, self.yielding, self.yield_clear, self.yields = None, False, None, 0

    def note_refused(self, transform, real=True):
        """The parking model had no way into the slot from here (real False: pretended, for training rows)."""
        self.refused_pose = (transform.location.x, transform.location.y, transform.rotation.yaw)
        self.refused_left, self.refused_real = False, bool(real)

    def note_accepted(self):
        self.refused_pose, self.refused_left = None, True

    def refused_distance(self, transform):
        x, y, yaw = self.refused_pose
        return math.hypot(transform.location.x-x, transform.location.y-y), abs((transform.rotation.yaw-yaw+180.) % 360.-180.)

    def refused(self, transform):
        """The Flow's input: refused, until the car has been REFUSED_AWAY from where (or a plan is taken)."""
        if self.refused_pose is None:
            return False
        if not self.refused_left and self.refused_distance(transform)[0] >= REFUSED_AWAY:
            self.refused_left = True
        return not self.refused_left

    def refused_local(self, transform):
        """The arbiter's input: the car stands where the parking model truly had no way in."""
        if self.refused_pose is None or not self.refused_real or not self.refused(transform):
            return False        # ... and has not left since (coming back is a new try)
        distance, turned = self.refused_distance(transform)
        return distance <= REFUSED_NEAR[0] and turned <= REFUSED_NEAR[1]

    def note_offer(self, t, valid, transform, speed):
        """The parking model's answer to an ask made while the Flow drives (HANDOVER_PLAN): a plan with a way in or not."""
        self.offer = (t, bool(valid))
        self.offers[0 if valid else 1] += 1
        if valid or abs(speed) >= .3:
            self.offer_lost = 0
            return
        self.offer_lost += 1
        if self.offer_lost >= OFFERS_LOST:      # no way in from where the Flow stopped: it has to leave the place
            self.offer_lost = 0
            self.note_refused(transform)

    def in_net(self, transform):
        gx, gy, gyaw = self.goal
        cx, cy = gx+AISLE_FROM_SLOT*math.cos(gyaw), gy+AISLE_FROM_SLOT*math.sin(gyaw)
        yaw = math.radians(transform.rotation.yaw)
        ax, ay = -math.sin(gyaw), math.cos(gyaw)
        if ax*math.cos(yaw)+ay*math.sin(yaw) < 0:
            ax, ay = -ax, -ay
        dx, dy = transform.location.x-cx, transform.location.y-cy
        s, lateral = ax*dx+ay*dy, -ay*dx+ax*dy
        heading = abs(math.atan2(-ay*math.cos(yaw)+ax*math.sin(yaw), ax*math.cos(yaw)+ay*math.sin(yaw)))
        return HANDOVER_NET[0] <= s <= HANDOVER_NET[1] and abs(lateral) <= HANDOVER_NET[2] and heading <= math.radians(HANDOVER_NET[3])

    def staged(self, transform):
        """safety.staged in the world: on the aisle centre line (5.45 m from the slot centre on the side the
        parked car faces) within 0.4 m, parallel to it within 8 degrees, STAGE_PAST..STAGE_MAX past the slot along
        the car's heading: where the CAA / DDP data start their half-circle reverse."""
        gx, gy, gyaw = self.goal
        cx, cy = gx+AISLE_FROM_SLOT*math.cos(gyaw), gy+AISLE_FROM_SLOT*math.sin(gyaw)
        yaw = math.radians(transform.rotation.yaw)
        ax, ay = -math.sin(gyaw), math.cos(gyaw)
        if ax*math.cos(yaw)+ay*math.sin(yaw) < 0:
            ax, ay = -ax, -ay
        dx, dy = transform.location.x-cx, transform.location.y-cy
        s, lateral = ax*dx+ay*dy, -ay*dx+ax*dy
        heading = abs(math.atan2(-ay*math.cos(yaw)+ax*math.sin(yaw), ax*math.cos(yaw)+ay*math.sin(yaw)))
        return STAGE_PAST <= s <= STAGE_MAX and abs(lateral) <= STAGE_LATERAL and heading <= math.radians(STAGE_HEADING)

    def competent(self, transform):
        """True where the parking model may take the car (measured; its data start before the slot):
        coming along the aisle towards the slot, up to STAGE_MAX past it, near the centre line and parallel to it."""
        gx, gy, gyaw = self.goal
        cx, cy = gx+AISLE_FROM_SLOT*math.cos(gyaw), gy+AISLE_FROM_SLOT*math.sin(gyaw)
        yaw = math.radians(transform.rotation.yaw)
        ax, ay = -math.sin(gyaw), math.cos(gyaw)
        if ax*math.cos(yaw)+ay*math.sin(yaw) < 0:
            ax, ay = -ax, -ay
        dx, dy = transform.location.x-cx, transform.location.y-cy
        s, lateral = ax*dx+ay*dy, -ay*dx+ax*dy
        heading = abs(math.atan2(-ay*math.cos(yaw)+ax*math.sin(yaw), ax*math.cos(yaw)+ay*math.sin(yaw)))
        return s <= STAGE_MAX and abs(lateral) <= .6 and heading <= math.radians(10.)

    def stage_inside(self, transform):
        """True if the car can stand where the reverse parking starts (staged()) inside the lot: its front at
        STAGE_PAST past the slot along the car's heading lies within LOT_BOUND."""
        gx, gy, gyaw = self.goal
        cx, cy = gx+AISLE_FROM_SLOT*math.cos(gyaw), gy+AISLE_FROM_SLOT*math.sin(gyaw)
        yaw = math.radians(transform.rotation.yaw)
        ax, ay = -math.sin(gyaw), math.cos(gyaw)
        if ax*math.cos(yaw)+ay*math.sin(yaw) < 0:
            ax, ay = -ax, -ay
        reach = STAGE_PAST+SPECS['half_length']
        x, y = cx+reach*ax, cy+reach*ay
        return LOT_BOUND[0] <= x <= LOT_BOUND[1] and LOT_BOUND[2] <= y <= LOT_BOUND[3]

    def prop_tracks(self, transform):
        """The props as standing objects for the gate (class 'vehicle', relevant at once): the Flow takes over when
        the planner's path runs into one."""
        rows = []
        for i, (x, y, yaw, length, width) in enumerate(self.props):
            lx, ly, _, _ = to_local(transform, x, y)
            rows.append(dict(object_id='prop-{}'.format(i), class_name='vehicle', x=lx, y=ly, vx=0., vy=0.,
                             yaw=yaw-math.radians(transform.rotation.yaw), length=length, width=width, age_s=0.,
                             hits=10, ever_moving=True))
        return rows

    def prop_futures(self, transform):
        """The props for the rule teacher: standing, with their size."""
        out = []
        for x, y, yaw, length, width in self.props:
            lx, ly, _, _ = to_local(transform, x, y)
            half = .5*math.hypot(length, width)
            out.append(dict(positions=[[lx, ly]]*41, half_length=half, half_width=half, static=True))
        return out

    def tracks(self, transform, walkers):
        rows = []
        for w in walkers:
            location, velocity, box = w['actor'].get_location(), w['actor'].get_velocity(), w['actor'].bounding_box
            x, y, vx, vy = to_local(transform, location.x, location.y, velocity.x, velocity.y)
            yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > .1 else 0.
            rows.append(dict(object_id='walker-{}'.format(w['id']), class_name='pedestrian', x=x, y=y, vx=vx, vy=vy,
                             yaw=yaw, length=max(.6, 2*box.extent.x), width=max(.6, 2*box.extent.y), age_s=0., hits=10,
                             ever_moving=True))
        return rows

    def perceived_tracks(self):
        """The people of the perception (seen_walkers: actor frame x, y, vx, vy, confidence) as the gate's tracks."""
        rows = []
        for k, w in enumerate(self.seen_walkers or []):
            if len(w) < 5 or float(w[4]) <= .5:
                continue
            x, y, vx, vy = (float(v) for v in w[:4])
            yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > .1 else 0.
            rows.append(dict(object_id='walker-p{}'.format(k), class_name='pedestrian', x=x, y=y, vx=vx, vy=vy,
                             yaw=yaw, length=.6, width=.6, age_s=0., hits=10, ever_moving=True))
        return rows

    def path_states(self, transform, tracker):
        """The teacher's plan left to drive, as the gate's K4 states [x, y, yaw, direction, 0, speed km/h] in the
        actor frame (rear axle points), from the plan point nearest to the car."""
        if tracker.path is None or len(tracker.path) < 2:
            return []
        yaw0 = math.radians(transform.rotation.yaw)
        rear = (transform.location.x-SPECS['rear_axle_to_center']*math.cos(yaw0),
                transform.location.y-SPECS['rear_axle_to_center']*math.sin(yaw0))
        start = max(0, tracker.index-2)
        near = start+int(np.argmin(np.hypot(tracker.path[start:, 0]-rear[0], tracker.path[start:, 1]-rear[1])))
        rows = []
        for (x, y), yaw, gear, speed in zip(tracker.path[near:], tracker.yaw[near:], tracker.gears[near:], tracker.speed[near:]):
            lx, ly, _, _ = to_local(transform, x, y)
            rows.append([lx, ly, (yaw-yaw0+math.pi) % (2*math.pi)-math.pi, 1 if gear >= 0 else -1, 0., 3.6*speed])
        return rows

    def static_mask(self, transform):
        """200 x 200 occupancy at 0.1 m around the actor (row r: x = 10-(r+.5)/10, column c: y = -10+(c+.5)/10),
        the frame of the worker's ExactRasterFootprintCollisionChecker."""
        cx, cy = transform.location.x, transform.location.y
        near = self.statics[np.hypot(self.statics[:, 0]-cx, self.statics[:, 1]-cy) < 18.]
        u = 10.-(np.arange(200)+.5)*.1
        v = -10.+(np.arange(200)+.5)*.1
        U, V = np.meshgrid(u, v, indexing='ij')
        yaw = math.radians(transform.rotation.yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        X, Y = cx+c*U-s*V, cy+s*U+c*V
        # the lot's edge: without it the car, drawing away from a walker, could leave the lot
        mask = (X < LOT_BOUND[0]) | (X > LOT_BOUND[1]) | (Y < LOT_BOUND[2]) | (Y > LOT_BOUND[3])
        if not len(near):
            return mask
        for bx, by, byaw, length, width in near:
            dx, dy = X-bx, Y-by
            a, b = math.cos(byaw), math.sin(byaw)
            mask |= (np.abs(a*dx+b*dy) <= length/2) & (np.abs(-b*dx+a*dy) <= width/2)
        return mask

    def observation(self, transform, speed, applied, base_steer, progress, t, tracks):
        gx, gy, _, _ = to_local(transform, self.goal[0], self.goal[1])
        dyaw = self.goal[2]-math.radians(transform.rotation.yaw)
        vector = np.zeros(68, np.float32)
        vector[4] = applied.steer
        vector[5], vector[6] = np.clip(gx/20., -1., 1.), np.clip(gy/20., -1., 1.)
        vector[10], vector[11] = math.cos(dyaw), math.sin(dyaw)
        vector[15] = min(1., t/EPISODE_SECONDS)
        vector[16] = base_steer
        vector[21] = progress
        speed_kmh = 3.6*abs(speed)
        info = dict(speed_kmh=speed_kmh, control_direction=self.direction, direction=self.direction,
                    base_steer_normalized=base_steer, unified_k4_feasible=True, progress=progress,
                    goal_distance_m=math.hypot(gx, gy), dynamic_state=dict(tracks=tracks),
                    gear_shift_speed_kmh=.25, gear_hold_remaining_s=0., gear_shift_settle_remaining_s=0.,
                    gear_request_confirm_s=0., gear_shift_settle_s=0., gear_min_hold_s=0., candidate_direction=0,
                    candidate_confirm_progress=0., unified_policy_active=True)
        observation = dict(vector=vector.tolist())
        if self.truth:
            observation['flow_static_physical_mask'] = self.static_mask(transform).tolist()
        return observation, info

    def perceive(self, t, transform, cameras, tracker=None, speed=0., applied=None):
        """The 6 cameras of this decision step (RGB uint8 [6, 300, 400, 3], the benchmark's order) to the server's
        perception - every decision step of the episode, before update(): its tracker and its refiner read the
        sequence. Returns the seconds it took there."""
        message = dict(cmd='perceive', t=t, first=not self.viewed,
                       pose=[transform.location.x, transform.location.y, transform.rotation.yaw],
                       goal=[float(g) for g in self.goal], refused_local=self.refused_local(transform))
        if tracker is not None:
            # what the gate forecasts in update(): the car's centre along the plan left, 3 s every 0.1 s - the arbiter
            # reads the same (and the server keeps it with the episode)
            reverse = bool(applied is not None and applied.reverse)
            signed = 3.6*speed if not reverse else -3.6*abs(speed)
            states = self.path_states(transform, tracker)
            forecast = relevance.forecast_path(states, 0, GATE_CONFIG, SPECS, signed)
            message.update(forecast=[[x, y, yaw] for _, x, y, yaw in forecast], planned=bool(states),
                           speed=signed/3.6, reverse=reverse)
        self.link.send(message)
        self.link.send_bytes(np.ascontiguousarray(cameras, np.uint8).tobytes())
        reply = self.link.recv()
        if not reply.get('ok'):
            raise RuntimeError('Flow worker perception: {}'.format(reply))
        self.viewed = True
        self.arbiter_p = reply.get('arbiter')
        self.rule = reply.get('rule')
        self.map, self.seen_walkers = reply.get('map'), reply.get('walkers')
        self.seconds.append(float(reply.get('seconds', 0.)))
        return float(reply.get('seconds', 0.))

    def update(self, t, transform, speed, applied, walkers, tracker, base_steer, futures=None):
        """Every DECISION_TICKS: one decision. With the latency on, what it gives is driven from the next decision
        step on (the one before is driven until then). True while the Flow drives."""
        held = self.action
        began = time.time()
        flowing = self.decide(t, transform, speed, applied, walkers, tracker, base_steer, futures)
        if self.seconds:
            self.seconds[-1] += time.time()-began
        if flowing:
            self.hows[self.how] = self.hows.get(self.how, 0)+1
        if not self.late:
            if flowing and not self.flowing:
                self.steer = float(applied.steer)
            self.flowing = flowing
            return flowing
        (now, action), self.pending = self.pending, (flowing, self.action if flowing else None)
        self.action = action if now else held
        if now and not self.flowing:
            self.steer = float(applied.steer)       # the wheel is where the tracker left it
        self.flowing = now
        return now

    def decide(self, t, transform, speed, applied, walkers, tracker, base_steer, futures=None):
        """Run the gate; while it holds, one Flow decision. True while the Flow should drive. The walkers and futures of
        the simulator go into the log, and to the server only when its check reads the truth."""
        if YIELD:
            return self.yield_decide(t)
        tracks = self.perceived_tracks() if GATE_PERCEIVED else self.tracks(transform, walkers)
        pose = [transform.location.x, transform.location.y, transform.rotation.yaw]
        history, self.poses = list(self.poses), (self.poses+[pose])[-6:]
        report = self.gate.update(t, tracks+self.prop_tracks(transform), self.path_states(transform, tracker), 0,
                                  3.6*speed if not applied.reverse else -3.6*abs(speed))
        walker_conflict = any(not str(r.get('object_id', '')).startswith('prop') for r in report.get('tracks', []))
        # the gate's own verdict, before the staging and quiet rules below change who drives (the label of an arbiter)
        self.gate_log = dict(t=round(float(t), 3), active=bool(report['active']), walker=bool(walker_conflict),
                             conflicts=[str(r.get('object_id', '')) for r in report.get('tracks', [])])
        if self.arbitrates and self.arbiter_p is not None:
            # the learned arbiter in the rule's place: is the plan's way blocked, by a walker, by a prop - with the
            # rule's own timing (active with a conflict, let go after gate_clear_s without one)
            p_walker, p_prop = self.arbiter_p[:2]
            if RISK_RULE:       # ablation: the rule's verdict in the arbiter's place
                p_walker = float(walker_conflict)
                p_prop = float(any(str(r.get('object_id', '')).startswith('prop') for r in report.get('tracks', [])))
            level = ARBITER_OFF if self.arbiter_active else ARBITER_ON
            walker_conflict = p_walker >= level
            if walker_conflict or p_prop >= level:
                self.arbiter_active, self.arbiter_clear = True, None
            elif self.arbiter_active:
                if self.arbiter_clear is None:
                    self.arbiter_clear = t
                if t-self.arbiter_clear+1e-6 >= GATE_CONFIG['gate_clear_s']:
                    self.arbiter_active = False
            self.gate_log.update(arbiter=[round(float(p_walker), 4), round(float(p_prop), 4)],
                                 arbiter_active=bool(self.arbiter_active))
            report = dict(report, active=self.arbiter_active)
            if SWITCH_ARBITER and len(self.arbiter_p) > 2:
                p_ready = float(self.arbiter_p[2])
                self.ready = p_ready >= (READY_OFF if self.ready else READY_ON)
                if DWELL:           # collection: the rule's hand-over after a dwell (see DWELL)
                    if self.refused(transform):
                        self.ready, self.dwell_until, self.given = False, None, False
                    elif self.active:
                        self.given = False
                        if self.hand_back and self.staged(transform) and abs(speed) < .3:
                            if self.dwell_until is None:
                                self.dwell_until = t+DWELL[0]+(DWELL[1]-DWELL[0])*float(np.random.random())
                                self.dwells += 1
                            self.ready = self.given = t >= self.dwell_until
                        else:
                            self.dwell_until = None
                    elif self.given:
                        self.ready = True
                    self.gate_log.update(dwell=self.dwell_until is not None, given=bool(self.given))
                if HANDOVER_PLAN:       # the parking model's own answer in the arbiter's `ready` place
                    if self.active:
                        fresh = self.offer is not None and self.offer[1] and t-self.offer[0] <= OFFER_FRESH
                        self.given = bool(fresh and (abs(speed) < .3 or not HANDOVER_STAND)
                                          and (HANDOVER_NET is None or self.in_net(transform)))
                    self.ready = bool(self.given)
                    self.gate_log.update(ready_state=bool(self.ready), arrived=bool(self.arrived),
                                         offer=None if self.offer is None else bool(self.offer[1]))
                self.gate_log.update(ready=round(p_ready, 4), ready_state=bool(self.ready))
                report = dict(report, active=self.arbiter_active or not self.ready)
        switched = SWITCH_ARBITER and self.arbitrates and self.arbiter_p is not None and len(self.arbiter_p) > 2
        if switched:
            self.restage = self.hand_back = False
        if not switched and self.active and self.hand_back and self.hand_back_at_start:
            # the Flow is done (at the reverse parking's start, or no way there): hand back whatever the gate says
            # - it forecasts the planner's old path, which may still run through a prop
            self.active, self.hand_back = False, False
            self.link.send(dict(cmd='reposition_train_transition', terminated=True, info=dict(outcome='handback')))
            self.link.recv()
            self.quiet_until = t+REENTRY_QUIET_S
            return False
        if self.restage:            # the parking model has no way into the slot from here: the Flow brings the car back to
            # where the reverse parking starts
            self.restage = False
            if not self.active:
                self.restages += 1
                report, walker_conflict = dict(report, active=True), True
        if not self.active and t < self.quiet_until and not walker_conflict:
            return False            # just handed back: the planner's new path gets a moment before props count
        if report['active']:
            self.clear_since = None
        elif not switched and self.active and self.hand_back_at_start:
            # the walkers are clear; the Flow leads the car on until it is past the slot on the aisle centre line,
            # parallel to it (the parking planner reverses in from there), at most STAGE_SECONDS
            if self.clear_since is None:
                self.clear_since = t
            # (where that start lies past the lot's end, the parking model drives again once the walkers are clear)
            # FLOW_HANDBACK=stop: the Flow keeps the car until it says it is done (it stops where the reverse parking
            # starts), as a teacher-led takeover does - not handed back the moment the car rolls into the staged box
            # (handed over rolling, 1.2 - 2.2 deg off the aisle, the parking model had no way in
            # from there, the Flow was asked again and gave the car back at once, for good)
            if ((HANDBACK_ON_STOP or not self.staged(transform)) and self.stage_inside(transform) and not self.hand_back
                    and t-self.clear_since < STAGE_SECONDS):
                report = dict(report, active=True)
        if not report['active']:
            if self.active:
                self.active = False
                self.link.send(dict(cmd='reposition_train_transition', terminated=True, info=dict(outcome='handback')))
                self.link.recv()
            return False
        self.direction = -1 if applied.reverse else 1
        progress = float(tracker.arc[min(tracker.index, len(tracker.arc)-1)]/max(tracker.arc[-1], 1e-3)) \
            if tracker.path is not None and len(tracker.path) > 1 else 0.
        # the props go into the policy's input as well (its 6 actor slots, class 'vehicle', standing, with their
        # size): the Flow goes round them, so it has to see them (and the worker's dynamic check keeps .12 m off)
        observation, info = self.observation(transform, speed, applied, base_steer, progress, t,
                                             tracks+self.prop_tracks(transform) if self.truth else [])
        cmd ='reposition_train_transition' if self.active else 'reposition_train_reset'
        if not self.active:
            self.activations += 1
        self.active = True
        message = dict(cmd=cmd, observation=observation, info=info, terminated=False, truncated=False, t=t)
        if True:
            gx, gy, _, _ = to_local(transform, self.goal[0], self.goal[1])
            dyaw = (self.goal[2]-math.radians(transform.rotation.yaw)+math.pi) % (2*math.pi)-math.pi
            message.update(goal_local=[gx, gy, dyaw])
            if self.truth or self.labels:
                message.update(futures=(futures or [])+self.prop_futures(transform))
            # for the BEV Flow (bev_flow.py), which draws its own BEV: the car and the scene in the world, the control
            # applied up to now and the poses of the last decision steps
            message['world'] = dict(pose=pose, goal=[float(g) for g in self.goal], speed=float(speed), refused=self.refused(transform),
                                    steer=float(applied.steer), reverse=bool(applied.reverse), history=history,
                                    statics=self.statics.tolist() if self.truth or self.labels else [])
        self.link.send(message)
        reply = self.link.recv()
        if not reply.get('ok', True) or reply.get('action') is None:
            raise RuntimeError('Flow worker reply: {}'.format(reply))
        self.action = [float(a) for a in reply['action']]
        self.hand_back = bool(reply.get('hand_back'))
        self.arrived = bool(reply.get('arrived'))
        self.how = reply.get('how')
        self.decisions += 1
        self.unsafe = int(reply.get('fallbacks', 0))
        return True

    def yield_decide(self, t):
        """FPS_YIELD: stand while the rule on the perception holds, gate_clear_s more after it lets go. True while
        the car stands for it (control() brakes: speed gate -1, no direction asked)."""
        walker, prop = (bool(v) for v in (self.rule or [0., 0.])[:2])
        if walker or prop:
            if not self.yielding:
                self.yields += 1
                self.activations += 1
            self.yielding, self.yield_clear = True, None
        elif self.yielding:
            if self.yield_clear is None:
                self.yield_clear = t
            if t-self.yield_clear+1e-6 >= GATE_CONFIG['gate_clear_s']:
                self.yielding = False
        self.gate_log = dict(t=round(float(t), 3), active=bool(self.yielding), walker=walker, prop=prop, rule='yield')
        if self.yielding:
            self.action, self.how = [self.steer, -1., 0.], 'yield'
            self.decisions += 1
        return self.yielding

    def control(self, carla, speed_control, speed):
        """The latest Flow action as a VehicleControl (the worker's speed gate -> km/h as its rollout reads it)."""
        steer, gate, request = self.action
        wanted = 0 if request == 0. or gate <= -1. else (1 if request > 0 else -1)
        kmh = min(1., max(0., (gate+1.)*.6))*(12. if wanted > 0 else 10.) if wanted else 0.
        if wanted and wanted != self.direction:
            if abs(speed) > .25/3.6:
                kmh = 0.                # stop first; the worker's preview switches only at rest
            else:
                self.direction = wanted
        self.steer += float(np.clip(steer-self.steer, -.1, .1))
        throttle, brake = speed_control(kmh/3.6, abs(speed), self.direction)
        return carla.VehicleControl(throttle=throttle, brake=brake, steer=float(np.clip(self.steer, -1., 1.)),
                                    reverse=self.direction < 0, manual_gear_shift=True, gear=-1 if self.direction < 0 else 1)

    def finish(self, folder, outcome):
        """A collection server writes the episode's decision rows to FOLDER/flow_decisions.npz."""
        if self.status.get('collector'):
            self.link.send(dict(cmd='collect_save', folder=folder, outcome=outcome))
            reply = self.link.recv()
            if not reply.get('ok'):
                raise RuntimeError('Flow collection server: {}'.format(reply))
            return reply.get('rows', 0)
        return 0

    def end(self, outcome):
        if self.active:
            self.link.send(dict(cmd='reposition_train_transition', terminated=True, info=dict(outcome=outcome)))
            self.link.recv()
            self.active = False

    def close(self):
        try:
            self.link.send(dict(cmd='close'))
            self.link.recv()
        except (EOFError, OSError):
            pass
        self.link.close()
