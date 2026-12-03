"""The system's models on the GPU, for any number of cars (drive.py through supervisor.FlowDriver; a thread and its
own tracker, refiner memory and Flow state per connection, one inference at a time):

  perceive  the 6 cameras of a decision step (every 0.2 s) -> the world state: the frozen perception (bev_evidence.py:
            DDP front end, YOLO-World, UniDepth) gives the evidence BEV, the refiner and the people tracker
            (bev_perceived.py) the static mask and the people. With the car's forecast along the parking plan the
            arbiter (bev_arbiter.py) answers P(a walker in the plan's way within 3 s), P(a prop in it).
  decide    while the supervisor lets the avoidance Flow drive: its candidates from the world state
            (bev_flow_runtime.py: the two likeliest intents, 4 chunks each, then the mean chunk of every other
            intent), the first that passes the safety check (safety.safe) is driven, none: the car stands.
            The reply is the chunk's first step [steer, speed gate, direction request] and `hand_back`: the Flow has
            brought the car to where the reverse parking starts and means to stay there.

--screen: what the safety check reads - `truth`, the simulator's objects (the static mask and the walkers' way the
car's side sends), or `perceived`, the world state of the cameras (people going on at their velocity).

Messages (multiprocessing.connection, dicts): ping; perceive {t, pose, goal, first, forecast, planned, speed, reverse}
followed by the images as bytes (RGB uint8 [6, 300, 400, 3]); reposition_train_reset (the Flow takes over) and
reposition_train_transition (its next step, or terminated: it lets go) {observation, info, world, futures,
goal_local, t}; close.
usage (Python 3.11, from scripts/): python structure_flow/system_server.py --refiner W/bev_refiner.pt
    --flow W/avoidance_flow.pt --arbiter W/arbiter.pt [--screen truth|perceived] [--port 6510]
"""
import argparse
import math
from multiprocessing import AuthenticationError
from multiprocessing.connection import Listener
from pathlib import Path
import sys
import threading
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import safety                                       # noqa: E402
HANDBACK_ON_STOP = __import__('os').environ.get('FLOW_HANDBACK', '') == 'stop'
# collection: the student stood RESCUE decisions in a row where the teacher's label moves - the teacher takes the rest
# of this takeover
RESCUE = int(__import__('os').environ.get('FLOW_RESCUE', '0'))
import bev_truth as T                               # noqa: E402
import evasion                                      # noqa: E402
import perceived_map                                # noqa: E402
import bev_flow_data                                # noqa: E402

GUARD_SECONDS, GUARD_GAP = 2.4, .25
BESIDE, BESIDE_UNSEEN = (3.4, 3.5), 2     # |x|, |y| m beside the car where a person unseen 2 steps hands over
# FPS_YIELD=1 (the comparison "parking model + yield rule", 2026-12-03): the reply carries `rule`, the verdict of the
# rule on the perception - [a perceived person comes within YIELD_GAP of the car along its plan in the next
# YIELD_SECONDS, a perceived prop (a small static component in the aisle, perceived_map.vehicles_of's leftover) lies
# within YIELD_GAP of that way]. The car's side stops while either holds (supervisor.YIELD).
YIELD = __import__('os').environ.get('FPS_YIELD', '') == '1'
YIELD_SECONDS, YIELD_GAP = 3., .25
HALF_LENGTH, HALF_WIDTH = 4.7917795/2, 2.16345/2          # vehicle.tesla.model3
SHARED = {}                  # the frozen perception, the refiner and the arbiter: one copy for every car


class Car:
    """One connection: the perception's memory of this car's episode and its Flow state."""

    def __init__(self, args, lock):
        import bev_flow_runtime
        import bev_perceived
        from open_frontend.tracker import Tracker
        self.lock, self.screen, self.evade, self.guard = lock, args.screen, int(args.evade), bool(args.guard)
        self.beside, self.teacher, self.teacher_drives = bool(args.beside), bool(args.teacher), args.teacher_drives
        self.rows, self.steps, self.segment, self.memory, self.led = [], [], 0, {}, False
        self.stood, self.rescues = 0, 0
        self.arrived = False
        self.latency, self.driving, self.how, self.detail = args.latency, None, None, {}
        self.lot = perceived_map.LotMap()
        self.flow = bev_flow_runtime.Runtime(args.flow, seed=args.seed, fallback=True)
        self.eyes = (bev_perceived.Perception(model=SHARED['refiner']), Tracker())
        self.seen = None            # the world state of the latest decision step
        self.staged = False

    def perceive(self, message, payload):
        """The 6 cameras of a decision step -> the static mask and the people of the perceived BEV, kept for the
        decision of the same step; the arbiter's verdict when the car's forecast along the plan comes with them."""
        began = time.perf_counter()
        perception, tracker = self.eyes
        if message.get('first'):
            tracker.reset()
            perception.reset()
            self.lot.reset([float(g) for g in message['goal']])
            self.driving = None
            self.rows, self.steps = [], []
        images = np.frombuffer(payload, np.uint8).reshape(6, 300, 400, 3)
        pose, goal = [float(v) for v in message['pose']], message['goal']
        c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
        dx, dy = goal[0]-pose[0], goal[1]-pose[1]
        target = [dx*c+dy*s, -dx*s+dy*c, (math.degrees(goal[2])-pose[2]+180.) % 360.-180.]
        evidence = SHARED['evidence']
        with self.lock:
            evidence.frontend.tracker = tracker
            e, v, _, _, _ = evidence(images, target, float(message['t']), pose)
            static, walkers = perception.step(e, v, pose)
        self.lot.update(static, e, pose)
        self.seen = dict(t=float(message['t']), static=static, walkers=walkers, seconds=time.perf_counter()-began)
        reply = dict(ok=True, people=int(walkers[:, 4].sum()), map=perceived_map.pack(self.lot.occupied()),
                     walkers=np.asarray(walkers).round(3).tolist())
        if message.get('forecast') is not None:
            forecast = np.asarray(message['forecast'], np.float32)
            planned, speed = bool(message.get('planned', True)), float(message.get('speed', 0.))
            with self.lock:
                verdict = SHARED['arbiter'](pose, [float(g) for g in goal], static, walkers, forecast, planned, speed,
                                            bool(message.get('reverse', False)), refused=bool(message.get('refused_local')))
            reply['arbiter'] = [float(v) for v in verdict]       # P walker, P prop (, P ready: a version 2 arbiter)
            if self.guard and self.blocked(forecast, walkers):
                reply['arbiter'][0] = max(reply['arbiter'][0], 1.)
            # a known person out of sight beside the car: where it is now is a guess of a metre either way, nearer
            # than the arbiter can judge - the Flow takes the car while it is there
            hidden = [t for t in perception.people.tracks if t['unseen'] >= BESIDE_UNSEEN
                      and (t['hits'] >= perception.people.CONFIRM or t['sure'])
                      and abs(t['ego'][0]) < BESIDE[0] and abs(t['ego'][1]) < BESIDE[1]]
            if hidden and self.beside:
                reply['arbiter'][0] = max(reply['arbiter'][0], 1.)
            if YIELD:
                reply['rule'] = self.yield_rule(forecast, walkers, static, e, pose)
        reply['seconds'] = time.perf_counter()-began
        if self.teacher:
            self.steps.append(dict(t=self.seen['t'], static=np.packbits(static), walkers=np.asarray(walkers, np.float32),
                                   pose=np.asarray(pose, np.float32), forecast=np.asarray(message.get('forecast', np.zeros((31, 3))), np.float32),
                                   planned=bool(message.get('planned', True)), speed=float(message.get('speed', 0.)),
                                   reverse=bool(message.get('reverse', False)), refused_local=bool(message.get('refused_local')),
                                   verdict=np.asarray((list(reply.get('arbiter', []))+[np.nan]*3)[:3], np.float32)))
        return reply

    @staticmethod
    def yield_rule(forecast, walkers, static, evidence, pose):
        """[walker, prop] (0/1) for FPS_YIELD: the car's centre along its plan (forecast, actor frame, every 0.1 s for
        3 s) against the perceived people, going on as they go, and against the perceived props."""
        poses = np.asarray(forecast, float).reshape(-1, 3)
        if not len(poses):
            return [0., 0.]
        steps = int(YIELD_SECONDS/.1)
        poses = np.concatenate((poses[:steps+1], np.repeat(poses[-1:], max(0, steps+1-len(poses)), 0)))
        people = [w for w in np.asarray(walkers, float).reshape(-1, 5) if w[4] > .5]
        walker = False
        if people:
            ahead = [dict(positions=[[w[0]+w[2]*.1*k, w[1]+w[3]*.1*k] for k in range(steps+1)]) for w in people]
            walker = float(evasion.people_gaps(poses[1::2][None, None], ahead).min()) < YIELD_GAP
        static = np.asarray(static, bool)
        props = static & ~perceived_map.vehicles_of(static, evidence, pose)
        X, Y = T.cell_centres()
        props &= ~((np.abs(X) <= HALF_LENGTH) & (np.abs(Y) <= HALF_WIDTH))      # the car itself
        prop = False
        if props.any():
            px, py = X[props], Y[props]
            for x, y, yaw in poses:
                c, s = math.cos(yaw), math.sin(yaw)
                dx, dy = px-x, py-y
                if np.any((np.abs(c*dx+s*dy) <= HALF_LENGTH+YIELD_GAP) & (np.abs(-s*dx+c*dy) <= HALF_WIDTH+YIELD_GAP)):
                    prop = True
                    break
        return [float(walker), float(prop)]

    @staticmethod
    def blocked(forecast, walkers):
        """The rule beside the arbiter: does a perceived person, going on as it goes, come within GUARD_GAP of the
        car as it follows its plan - or stands - in the next GUARD_SECONDS?"""
        people = [w for w in np.asarray(walkers, float) if w[4] > .5]
        poses = np.asarray(forecast, float).reshape(-1, 3)
        if not people or not len(poses):
            return False
        steps = int(GUARD_SECONDS/.1)
        poses = np.concatenate((poses[:steps], np.repeat(poses[-1:], max(0, steps-len(poses)), 0)))[1::2]
        ahead = [dict(positions=[[w[0]+w[2]*.1*k, w[1]+w[3]*.1*k] for k in range(steps+1)]) for w in people]
        return float(evasion.people_gaps(poses[None, None], ahead).min()) < GUARD_GAP

    def ahead(self, message, seen):
        """The decision takes effect LATENCY later: the car, the people and the static mask as they will be then, from
        what the car is doing now (its last command held). Returns world, info, seen, goal_local."""
        world, info, goal = dict(message['world']), dict(message['info']), message['goal_local']
        info['base_steer_normalized'] = float(world['steer'])
        if not self.latency:
            return world, info, seen, goal
        reverse = bool(world['reverse'])
        if self.driving is not None:
            steer, fraction, gear = self.driving
        else:                       # the tracker drives: it goes on as it is
            gear = 2 if reverse else 0
            steer, fraction = float(world['steer']), abs(float(world['speed']))/((10. if reverse else 12.)/3.6)
        state = dict(info, control_direction=-1 if reverse else 1)
        steps = int(round(self.latency/safety.DT))
        x, y, yaw, speed = safety.rollout(np.array([[steer, fraction]]*4), np.full(4, gear), state, 'hold')[steps-1][:4]
        c, s = math.cos(math.radians(world['pose'][2])), math.sin(math.radians(world['pose'][2]))
        px, py, pyaw = world['pose']
        world['pose'] = [px+c*x-s*y, py+s*x+c*y, pyaw+math.degrees(yaw)]
        world['speed'] = math.copysign(speed, float(world['speed'])) if abs(speed) > 1e-3 else 0.
        now = float(world['steer'])
        world['steer'] = info['base_steer_normalized'] = now+max(-2.*self.latency, min(2.*self.latency, steer-now))
        info['speed_kmh'] = 3.6*speed
        cy, sy = math.cos(yaw), math.sin(yaw)

        def local(u, v):
            return cy*(u-x)+sy*(v-y), -sy*(u-x)+cy*(v-y)
        walkers = np.array(seen['walkers'], np.float32)
        for w in walkers:
            if w[4] > .5:
                w[0], w[1] = local(w[0]+w[2]*self.latency, w[1]+w[3]*self.latency)
                w[2], w[3] = cy*w[2]+sy*w[3], -sy*w[2]+cy*w[3]
        ex, ey = T.cell_centres()
        row = np.floor((T.X_HALF-(x+cy*ex-sy*ey))/T.CELL).astype(int)
        col = np.floor((y+sy*ex+cy*ey+T.Y_HALF)/T.CELL).astype(int)
        inside = (row >= 0) & (row < T.ROWS) & (col >= 0) & (col < T.COLS)
        static = np.zeros((T.ROWS, T.COLS), bool)
        static[inside] = np.asarray(seen['static'], bool)[row[inside], col[inside]]
        gx, gy = local(goal[0], goal[1])
        return world, info, dict(seen, static=static, walkers=walkers), [gx, gy, (goal[2]-yaw+math.pi) % (2*math.pi)-math.pi]

    def label(self, message, world, info, goal_local):
        """Training only: what the rule teacher would do at the state this decision is for (the car `ahead`, the
        simulator's objects at that time), and that state's true BEV. Recorded, never read by anything that drives."""
        import teacher
        lead = int(round(self.latency/.1))
        px, py, pyaw = message['world']['pose']
        qx, qy, qyaw = world['pose']
        c0, s0, c1, s1 = (f(math.radians(a)) for a in (pyaw, qyaw) for f in (math.cos, math.sin))

        def moved(p):
            p = np.asarray(p, float)
            X, Y = px+c0*p[:, 0]-s0*p[:, 1]-qx, py+s0*p[:, 0]+c0*p[:, 1]-qy
            return np.stack((c1*X+s1*Y, -s1*X+c1*Y), 1)
        futures = []
        for f in message['futures']:
            p = moved(f['positions'])
            p = p if f.get('static') else np.concatenate((p[lead:], p[-1:]+(p[-1:]-p[-2:-1])*np.arange(1, lead+1)[:, None]))
            futures.append(dict(f, positions=p))
        static = np.zeros((T.ROWS, T.COLS), bool)
        for x, y, yaw, length, width in message['world']['statics']:
            if math.hypot(x-qx, y-qy) < T.X_HALF+T.Y_HALF+4.:
                T.paint(static, world['pose'], x, y, yaw, length, width)
        mask200, _ = safety.perceived_scene(dict(static=static, walkers=np.zeros((0, 5))), world['pose'])
        state = dict(info, steer_now=float(world['steer']), base_steer_normalized=float(message['info'].get('base_steer_normalized', 0.)),
                     refused=bool(message['world'].get('refused')))
        actions, gears, reason = teacher.decide(state, mask200, futures, goal_local, self.memory)
        walkers = np.zeros((bev_flow_data.WALKERS, 5), np.float32)
        moving = sorted((f for f in futures if not f.get('static')), key=lambda f: math.hypot(*f['positions'][0]))
        for k, f in enumerate(moving[:bev_flow_data.WALKERS]):
            p = f['positions']
            walkers[k] = (p[0][0], p[0][1], (p[5][0]-p[0][0])/.5, (p[5][1]-p[0][1])/.5, 1.)
        return actions, gears, reason, np.packbits(static), walkers

    def save(self, folder):
        """Training only: the decisions with the teacher's labels, and every step's perception with the forecast."""
        import os
        if self.rows:
            np.savez_compressed(os.path.join(folder, 'flow_decisions.npz'), **{k: np.array([r[k] for r in self.rows]) for k in self.rows[0]})
        if self.steps:
            np.savez_compressed(os.path.join(folder, 'steps.npz'), **{k: np.array([r[k] for r in self.steps]) for k in self.steps[0]})
        return len(self.rows)

    def decide(self, message):
        """One step of the avoidance Flow: the first of its candidates that is safe, else evade, else stand
        (evasion.choose)."""
        seen = self.seen
        if seen is None or abs(seen['t']-float(message.get('t', 0.))) > 1e-3:
            raise RuntimeError('no perceived BEV for the decision at t = {}'.format(message.get('t')))
        world, info, seen, goal_local = self.ahead(message, seen)
        flow_info = dict(info, base_steer_normalized=float(message['info'].get('base_steer_normalized', 0.)))
        with self.lock:
            proposed = self.flow.candidates(world, flow_info, [], seen)
        if self.screen == 'perceived':
            mask200, moving = safety.perceived_scene(seen, world['pose'])
        else:
            mask200 = np.asarray(message['observation']['flow_static_physical_mask'], bool)
            moving = [f for f in message['futures'] if not f.get('static')]         # the props are in the mask
        if self.evade > 0:
            chosen, self.how, self.detail = evasion.choose(proposed, info, mask200, moving)
        elif self.evade == 0:
            chosen, self.how, self.detail = (next((c for c in proposed if safety.safe(c['actions'], c['gears'], info,
                                                                                     mask200, moving)), None), 'flow', {})
        else:           # ablation: no safety filter, the Flow's first candidate as it is
            chosen, self.how, self.detail = (proposed[0] if len(proposed) else None), 'flow', {}
        if chosen is None:
            chosen = dict(actions=np.array([[float(world['steer']), 0.]]*4, np.float32), gears=np.ones(4, np.int64),
                          intent=bev_flow_data.intent_of('stop', 1), probability=0.)
        elif chosen['intent'] is None:
            chosen = dict(chosen, intent=bev_flow_data.intent_of('stop', 1))
        label = self.label(message, world, info, goal_local) if self.teacher else None
        if label is not None and RESCUE and not self.led:
            self.stood = self.stood+1 if int(chosen['gears'][0]) == 1 and int(label[1][0]) != 1 else 0
            if self.stood >= RESCUE:
                self.led, self.stood, self.rescues = True, 0, self.rescues+1
                print('rescue: the teacher takes the takeover at t = {:.1f} ({})'.format(float(message['t']), label[2]), flush=True)
        if label is not None and self.led:          # training: the teacher has this takeover
            chosen = dict(actions=np.asarray(label[0], np.float32), gears=np.asarray(label[1], np.int64),
                          intent=bev_flow_data.intent_of(str(label[2]), int(label[1][0])), probability=1.)
            self.how = 'teacher'
        self.flow.executed(chosen['actions'], chosen['gears'], chosen['intent'])
        if label is not None:
            self.rows.append(dict(t=float(message['t']), segment=self.segment, valid=True, target_actions=np.asarray(label[0], np.float32),
                                  target_gears=np.asarray(label[1], np.int64), target_source=str(label[2]), expert=self.led,
                                  condition=np.r_[np.zeros(4), flow_info['base_steer_normalized'], np.zeros(5), np.zeros(18)].astype(np.float32),
                                  student_vector=np.asarray(self.flow.last_vector, np.float32), student_intent=int(chosen['intent']),
                                  student_static=np.packbits(seen['static']), student_walkers=np.asarray(seen['walkers'], np.float32),
                                  pose=np.asarray(world['pose'], np.float32), truth_static=label[3], truth_walkers=label[4], how=self.how,
                                  refused=bool(message['world'].get('refused'))))
        self.driving = (float(chosen['actions'][0, 0]), float(chosen['actions'][0, 1]), int(chosen['gears'][0]))
        # the Flow is done where the reverse parking starts and it means to stay there
        self.staged = chosen['intent'] == 0 and bool(safety.staged(goal_local))
        # the Flow has arrived: it stops with the intent `stage` (supervisor.HANDOVER_PLAN) - wherever that is
        self.arrived = chosen['intent'] == 0 and int(chosen['gears'][0]) == 1
        if HANDBACK_ON_STOP:        # ... and its chunk is a stop (supervisor.HANDBACK_ON_STOP)
            self.staged = self.staged and int(chosen['gears'][0]) == 1
        if label is not None and self.led:
            self.staged = self.arrived = label[2] in ('staged', 'stage_blocked')
        return safety.first_action(chosen['actions'], chosen['gears'])


def serve_one(connection, args, lock):
    car = Car(args, lock)
    with connection:
        while True:
            try:
                message = connection.recv()
                cmd = message.get('cmd')
                payload = connection.recv_bytes() if cmd == 'perceive' else None
            except (EOFError, ConnectionError, OSError):
                return
            try:
                if cmd == 'ping':
                    reply = dict(ok=True, perceive=True, arbiter=True, collector=bool(args.teacher), labels=bool(args.teacher), screen=args.screen, latency=args.latency)
                elif cmd == 'perceive':
                    reply = car.perceive(message, payload)
                elif cmd == 'reposition_train_reset':
                    car.flow.new_segment()
                    car.driving = None
                    car.segment, car.memory = car.segment+1, {}
                    car.led = bool(car.teacher and np.random.random() < car.teacher_drives)
                    car.stood = 0
                    reply = dict(ok=True, action=car.decide(message).tolist(), hand_back=car.staged, arrived=car.arrived, how=car.how, detail=car.detail)
                elif cmd == 'reposition_train_transition':
                    if message.get('terminated') or message.get('truncated'):
                        car.driving = None
                        reply = dict(ok=True, action=None, episode_done=True)
                    else:
                        reply = dict(ok=True, action=car.decide(message).tolist(), hand_back=car.staged, arrived=car.arrived, how=car.how, detail=car.detail)
                elif cmd == 'collect_save':
                    reply = dict(ok=True, rows=car.save(message['folder']))
                elif cmd == 'close':
                    connection.send(dict(ok=True))
                    return
                else:
                    reply = dict(ok=False, error='unknown command {}'.format(cmd))
            except Exception as error:      # keep the other cars running; the client raises on ok=False
                import traceback
                traceback.print_exc()
                reply = dict(ok=False, error=repr(error))
            connection.send(reply)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--refiner', type=Path, required=True, help='bev_refiner.py checkpoint')
    parser.add_argument('--flow', type=Path, required=True, help='bev_flow.py checkpoint: the avoidance Flow')
    parser.add_argument('--arbiter', type=Path, required=True, help='bev_arbiter.py checkpoint')
    parser.add_argument('--screen', choices=('truth', 'perceived'), default='perceived',
                        help='what the safety check reads: the simulator, or the perceived world state')
    parser.add_argument('--port', type=int, default=6510)
    parser.add_argument('--latency', type=float, default=.2, help='s until a decision takes effect: the Flow decides for then (0: at once)')
    parser.add_argument('--evade', type=int, default=1, help='0: the 1.3 s check only, without the long look of evasion.py; -1: no check at all (ablation)')
    parser.add_argument('--guard', type=int, default=0, help='1: comparison, the rule of blocked() beside the arbiter')
    parser.add_argument('--beside', type=int, default=0, help='1: comparison, the rule for a person out of sight beside the car')
    parser.add_argument('--teacher', help='training only: the folder with teacher.py, whose label of every decision is recorded '
                        '(it never drives)')
    parser.add_argument('--teacher-drives', type=float, default=0., help='training only: share of the takeovers the teacher drives')
    parser.add_argument('--authkey', default='lot-flow')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    if args.teacher:
        sys.path.insert(0, args.teacher)
    import bev_arbiter
    import bev_evidence
    import bev_refiner
    SHARED.update(evidence=bev_evidence.Evidence(), refiner=bev_refiner.load(str(args.refiner)),
                  arbiter=bev_arbiter.Runtime(str(args.arbiter)))
    lock = threading.Lock()
    with Listener(('127.0.0.1', args.port), authkey=args.authkey.encode()) as listener:
        print('[SYSTEM] listening {} safety check on {}'.format(args.port, args.screen), flush=True)
        while True:
            try:
                connection = listener.accept()
            except (EOFError, OSError, AuthenticationError):
                continue
            threading.Thread(target=serve_one, args=(connection, args, lock), daemon=True).start()


if __name__ == '__main__':
    main()
