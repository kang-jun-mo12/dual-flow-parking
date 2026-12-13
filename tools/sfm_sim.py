"""sfm_sim.py: the random-route pedestrians (sfm_scene + ped_sfm) without CARLA, against a car that replays a recorded
benchmark episode's drive (same slot, start, parked cars).

  python tools/sfm_sim.py RUN_DIR [--cells 0-95] [--k 0] [--car replay|cautious] [--gif OUT_DIR --gif-cells 3,17]

car replay:   the recorded drive as it was (the pedestrians react to it, it does not react to them)
car cautious: the recorded drive, held while a pedestrian is within 3 m ahead of the car's motion (a car that waits
              for people) - car and pedestrians must never wait for each other (deadlock: the car held > 12 s)
Per scene: pedestrians, their status, the closest gap to the car's body and to each other, the largest turn rate and
braking, the time stood in the car's way; a summary over the cells.
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get('SFM_SCRIPTS') or os.path.join(HERE, '..', 'scripts', 'structure_flow'))
import ped_sfm          # noqa: E402
import sfm_scene        # noqa: E402

DT = 1./30
CAR_L, CAR_W = 4.79, 2.16       # the ego's body (vehicle.lincoln.mkz2017)


def load(run, n):
    folder = glob.glob(os.path.join(run, 'ep{:05d}_*'.format(n)))
    folder = [f for f in folder if os.path.exists(os.path.join(f, 'frames.json'))]
    if not folder:
        return None
    folder = sorted(folder)[-1]
    meta = json.load(open(os.path.join(folder, 'meta.json')))
    frames = json.load(open(os.path.join(folder, 'frames.json')))
    track = np.array([[f['t'], f['x'], f['y'], math.radians(f['yaw'])] for f in frames], float)
    parked = [(p['x'], p['y'], math.radians(p['yaw']), p['length'], p['width']) for p in meta['parked']]
    return meta, track, parked


def car_at(track, s):
    """The car at replay time s (linear in x, y, yaw): dict for ped_sfm."""
    t = track[:, 0]
    s = min(max(s, t[0]), t[-1])
    i = int(np.searchsorted(t, s))
    i = min(max(i, 1), len(t)-1)
    a, b = track[i-1], track[i]
    w = 0. if b[0] == a[0] else (s-a[0])/(b[0]-a[0])
    yaw = a[3]+ped_sfm.wrap(b[3]-a[3])*w
    x, y = a[1]+(b[1]-a[1])*w, a[2]+(b[2]-a[2])*w
    dt = max(b[0]-a[0], 1e-3)
    vx, vy = (b[1]-a[1])/dt, (b[2]-a[2])/dt
    speed = vx*math.cos(yaw)+vy*math.sin(yaw)
    return dict(x=x, y=y, yaw=yaw, length=CAR_L, width=CAR_W, speed=speed, yaw_rate=ped_sfm.wrap(b[3]-a[3])/dt)


def ahead_of_car(car, ped, reach=3.):
    """A pedestrian within reach (m) ahead of the car's motion (behind it when it reverses), within its width + 0.5."""
    c, s = math.cos(car['yaw']), math.sin(car['yaw'])
    dx, dy = ped.p[0]-car['x'], ped.p[1]-car['y']
    lx, ly = c*dx+s*dy, -s*dx+c*dy
    half = car['length']/2.
    if abs(ly) > car['width']/2.+.5+ped.radius:
        return False
    if car['speed'] >= -.05:
        return half-.2 < lx < half+reach
    return -half-reach < lx < -half+.2


YIELD_T = np.arange(0., 3.01, .2)     # s of the car's way ahead the yield rule looks (system_server.yield_rule: 3 s)
YIELD_GAP, YIELD_CLEAR = .25, .6        # m; s clear before it goes on (supervisor gate_clear_s)
LIMIT, STUCK = 90., 20.                 # drive.py EPISODE_LIMIT, STUCK_SECONDS (not 1 m on in 20 s)


SWERVE_REACH, SWERVE_GAP, SWERVE_MAX, SWERVE_SLOPE = 25., 2.3, 1.9, .9   # m ahead, m from the pedestrian, m, lateral per m on


def shifted(c, lat):
    c = dict(c)
    c['x'], c['y'] = c['x']-math.sin(c['yaw'])*lat, c['y']+math.cos(c['yaw'])*lat
    return c


def swerve_target(car, peds):
    """'swerve': the lateral offset off the replayed drive that keeps SWERVE_GAP from the blind
    pedestrians ahead while the car drives along the aisle (else 0)."""
    if abs(math.cos(car['yaw']-math.pi/2.)) < .77:
        return 0.
    c, s = math.cos(car['yaw']), math.sin(car['yaw'])
    want = 0.
    for p in peds:
        if p.blind is None or p.mode == 'waiting':
            continue
        dx, dy = p.p[0]-car['x'], p.p[1]-car['y']
        lx, ly = c*dx+s*dy, -s*dx+c*dy
        if -car['length'] < lx < SWERVE_REACH and abs(ly) < SWERVE_GAP+.6:
            t = ly-math.copysign(SWERVE_GAP, ly if abs(ly) > .05 else 1.)
            want = t if abs(t) > abs(want) else want
    return max(-SWERVE_MAX, min(SWERVE_MAX, want))


def yield_conflict(track, s, peds, lat=0., lat_to=0., skip_blind=False):
    """The yield rule (FPS_YIELD) on the replayed drive: the car's next 3 s against each pedestrian going on as it goes."""
    boxes = []
    for tau in YIELD_T:
        c = shifted(car_at(track, s+tau), lat+(lat_to-lat)*min(1., tau/1.5))
        boxes.append((c['x'], c['y'], c['yaw'], c['length'], c['width']))
    for p in peds:
        if p.mode == 'waiting' or (skip_blind and p.blind is not None and abs(math.cos(boxes[0][2]-math.pi/2.)) > .77):
            continue
        vx, vy = p.speed*math.cos(p.heading), p.speed*math.sin(p.heading)
        if min(math.hypot(p.p[0]-b[0], p.p[1]-b[1]) for b in boxes) > 9.:
            continue
        for tau, b in zip(YIELD_T, boxes):
            if ped_sfm.point_gap(p.p[0]+vx*tau, p.p[1]+vy*tau, b)[0]-p.radius < YIELD_GAP:
                return True
    return False


def xy(c):
    return c['x'], c['y']


def simulate(meta, track, parked, k, car_mode, keep=False):
    n = meta['n']
    sfm_scene.SCENE_K = k
    slot = meta['slot']
    start = tuple(meta['start'])
    scene = sfm_scene.Plan(slot, start, sfm_scene.scene_seed(n))
    walk_map, specs = scene.plan(parked)
    peds = [sfm_scene.pedestrian(s, scene) for s in specs]
    crowd = ped_sfm.Crowd(walk_map, peds, exits=scene.exits())
    t, s_replay, held, held_max = 0., 0., 0., 0.
    end = track[-1, 0]+90. if car_mode in ('replay', 'cautious') else LIMIT+.5
    rule_on, clear_since, tick = False, None, 0
    finished, moved_at, moved_from, stuck_at = None, 0., (track[0, 1], track[0, 2]), None
    stats = {p.name: dict(car_gap=9., ped_gap=9., turn=0., brake=0., in_way_stood=0., ped_into_car=0, hit=0, hit_speed=0.) for p in peds}
    frames = []
    last = {p.name: (p.heading, p.speed) for p in peds}
    lat, lat_to = 0., 0.
    while t < end:
        car = car_at(track, s_replay)
        if car_mode == 'swerve':
            lat_to = swerve_target(car, peds)
            car = shifted(car, lat)
        if s_replay >= track[-1, 0] or held > 0.:      # held (cautious) or the drive over: the car stands
            car['speed'] = car['yaw_rate'] = 0.
        commands = crowd.step(t, DT, car)
        for p in peds:
            if p.mode == 'waiting':
                continue
            h, v = commands.get(p.name, (p.heading, 0.))
            st = stats[p.name]
            h0, v0 = last[p.name]
            st['turn'] = max(st['turn'], abs(ped_sfm.wrap(h-h0))/DT if v > .2 else 0.)
            st['brake'] = max(st['brake'], (v0-v)/DT)
            last[p.name] = (h, v)
            box = (car['x'], car['y'], car['yaw'], car['length'], car['width'])
            before = ped_sfm.point_gap(p.p[0], p.p[1], box)[0]-p.radius
            p.p = (p.p[0]+v*math.cos(h)*DT, p.p[1]+v*math.sin(h)*DT)
            after = ped_sfm.point_gap(p.p[0], p.p[1], box)[0]-p.radius
            if after < .02 and after < before-1e-4:
                st['ped_into_car'] += 1         # its own step took it onto the car's body
            elif after < 0. and abs(car['speed']) > .05 and not st['hit']:
                st['hit'], st['hit_speed'] = 1, abs(car['speed'])      # the car ran into it
            st['car_gap'] = min(st['car_gap'], after)
            for o in peds:
                if o is not p and o.mode != 'waiting':
                    st['ped_gap'] = min(st['ped_gap'], math.hypot(o.p[0]-p.p[0], o.p[1]-p.p[1])-p.radius-o.radius)
            if v < .05 and p.mode == 'walking' and not p.holding and p.pause is None and scene.in_corridor(p.p):
                st['in_way_stood'] += DT
        # the car
        if car_mode in ('yieldrule', 'swerve') and s_replay < track[-1, 0]:
            if tick % 3 == 0:
                if yield_conflict(track, s_replay, peds, lat, lat_to, car_mode == 'swerve'):
                    rule_on, clear_since = True, None
                elif rule_on:
                    clear_since = t if clear_since is None else clear_since
                    if t-clear_since >= YIELD_CLEAR:
                        rule_on = False
            stop = rule_on
        else:
            stop = car_mode == 'cautious' and s_replay < track[-1, 0] and any(
                p.mode != 'waiting' and ahead_of_car(car, p) for p in peds)
        if stop:
            held += DT
            held_max = max(held_max, held)
        else:
            held = 0.
            if car_mode == 'swerve':
                ds = math.hypot(*(np.array(xy(car_at(track, s_replay+DT)))-np.array(xy(car_at(track, s_replay)))))
                step = SWERVE_SLOPE*ds
                lat += max(-step, min(step, lat_to-lat))
            s_replay += DT
        if finished is None and s_replay >= track[-1, 0]:
            finished = t
        if math.hypot(car['x']-moved_from[0], car['y']-moved_from[1]) > 1.:
            moved_at, moved_from = t, (car['x'], car['y'])
        elif finished is None and stuck_at is None and t-moved_at > STUCK:
            stuck_at = t
        tick += 1
        if car_mode in ('yieldrule', 'swerve') and (stuck_at is not None or finished is not None):
            break
        if keep and int(round(t/DT)) % 3 == 0:
            frames.append(dict(t=t, car=dict(car), peds=[(p.p, p.heading, p.mode, p.status, p.speed) for p in peds]))
        t += DT
        if s_replay >= track[-1, 0] and t > track[-1, 0]+4. and all(p.mode != 'walking' or p.holding for p in peds):
            break       # (one still holding for its trigger once the car has parked never sets off)
    drive = float(track[-1, 0]-track[0, 0])
    outcome = 'stuck' if stuck_at is not None else ('timeout' if finished is None or finished > LIMIT else 'parked')
    out = dict(n=n, slot=slot, peds=len(peds), held_max=round(held_max, 1), deadlock=held_max > 12., t=round(t, 1),
               drive=round(drive, 1), finished=None if finished is None else round(finished, 1), outcome=outcome,
               specs=[dict(name=s['name'], role=s['role'], runner=s['runner'], start=s['start_kind'], end=s['end_kind'], via=bool(s['via']), crosses=s['crosses'],
                           pace=s['pace'], attentive=s['attentive'], start_t=s['start_t'], length=s['length']) for s in specs],
               result=[dict(name=p.name, status=p.status, mode=p.mode, events=[e['event'] for e in p.events], set_off=not p.holding,
                            **{a: round(b, 2) for a, b in stats[p.name].items()}) for p in peds])
    return out, frames, walk_map, specs, parked


def gif(path, frames, walk_map, specs, parked, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import animation, patches, transforms
    fig, ax = plt.subplots(figsize=(4.6, 7.2), dpi=90)
    colors = ['tab:red', 'tab:blue', 'tab:green']

    def box_patch(b, **kw):
        x, y, yaw, length, width = b
        r = patches.Rectangle((-length/2., -width/2.), length, width, **kw)
        r.set_transform(transforms.Affine2D().rotate(yaw).translate(x, y)+ax.transData)
        return r

    def draw(i):
        ax.clear()
        ax.set_xlim(264, 305)
        ax.set_ylim(-242, -180)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for b in parked:
            ax.add_patch(box_patch(b, color='0.75'))
        for b in walk_map.closed:
            ax.add_patch(box_patch(b, fill=False, ls='--', ec='orange'))
        for k, s in enumerate(specs):
            r = np.array(s['route'])
            ax.plot(r[:, 0], r[:, 1], ':', color=colors[k % 3], lw=.8)
        f = frames[i]
        c = f['car']
        ax.add_patch(box_patch((c['x'], c['y'], c['yaw'], c['length'], c['width']), color='k', alpha=.8))
        for k, (p, h, mode, status, _) in enumerate(f['peds']):
            if mode == 'waiting':
                continue
            ax.add_patch(patches.Circle(p, .3, color=colors[k % 3]))
            ax.plot([p[0], p[0]+.7*math.cos(h)], [p[1], p[1]+.7*math.sin(h)], color=colors[k % 3], lw=1.5)
            if status != 'walking':
                ax.text(p[0]+.5, p[1]+.5, status, fontsize=6, color=colors[k % 3])
        ax.set_title('{}  t={:.1f}s'.format(title, f['t']), fontsize=8)
    anim = animation.FuncAnimation(fig, draw, frames=len(frames), interval=100)
    anim.save(path, writer=animation.PillowWriter(fps=10))
    plt.close(fig)


def sheet(path, frames, walk_map, specs, parked, title, count=8):
    """count snapshots in a row, each with the pedestrians' trails so far (a still to look at)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import patches, transforms
    colors = ['tab:red', 'tab:blue', 'tab:green']
    picks = np.linspace(0, len(frames)-1, count).astype(int)
    fig, axes = plt.subplots(1, count, figsize=(2.3*count, 4.2), dpi=110)
    for ax, i in zip(axes, picks):
        def box_patch(b, **kw):
            x, y, yaw, length, width = b
            r = patches.Rectangle((-length/2., -width/2.), length, width, **kw)
            r.set_transform(transforms.Affine2D().rotate(yaw).translate(x, y)+ax.transData)
            return r
        ax.set_xlim(264, 305)
        ax.set_ylim(-242, -180)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for b in parked:
            ax.add_patch(box_patch(b, color='0.8'))
        for b in walk_map.closed:
            ax.add_patch(box_patch(b, fill=False, ls='--', ec='orange'))
        car_trail = np.array([[f['car']['x'], f['car']['y']] for f in frames[:i+1]])
        ax.plot(car_trail[:, 0], car_trail[:, 1], color='k', lw=.6, alpha=.5)
        c = frames[i]['car']
        ax.add_patch(box_patch((c['x'], c['y'], c['yaw'], c['length'], c['width']), color='k', alpha=.8))
        for k in range(len(specs)):
            trail = np.array([f['peds'][k][0] for f in frames[:i+1] if f['peds'][k][2] != 'waiting'] or [[np.nan, np.nan]])
            ax.plot(trail[:, 0], trail[:, 1], color=colors[k % 3], lw=1.)
            p, h, mode, status, v = frames[i]['peds'][k]
            if mode != 'waiting':
                ax.add_patch(patches.Circle(p, .35, color=colors[k % 3]))
                ax.plot([p[0], p[0]+1.2*math.cos(h)], [p[1], p[1]+1.2*math.sin(h)], color=colors[k % 3], lw=1.2)
                if status != 'walking':
                    ax.text(p[0]+.6, p[1]+.6, status[:9], fontsize=5, color=colors[k % 3])
        ax.set_title('t={:.1f}s'.format(frames[i]['t']), fontsize=7)
    fig.suptitle(title, fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--cells', default='0-95')
    ap.add_argument('--k', type=int, default=0)
    ap.add_argument('--car', default='replay', choices=('replay', 'cautious', 'yieldrule', 'swerve'))
    ap.add_argument('--gif')
    ap.add_argument('--gif-cells', default='')
    ap.add_argument('--json')
    args = ap.parse_args()
    a, b = (int(v) for v in args.cells.split('-')) if '-' in args.cells else (int(args.cells), int(args.cells))
    gif_cells = {int(v) for v in args.gif_cells.split(',') if v}
    rows = []
    for n in range(a, b+1):
        got = load(args.run, n)
        if got is None:
            continue
        meta, track, parked = got
        out, frames, walk_map, specs, parked = simulate(meta, track, parked, args.k, args.car, keep=n in gif_cells)
        rows.append(out)
        line = 'n{:3d} s{} peds {} held {:4.1f}{} {} {}/{}'.format(n, meta['slot'], out['peds'], out['held_max'], ' DEADLOCK' if out['deadlock'] else '',
                                                         out['outcome'], out['finished'], out['drive'])
        for s, r in zip(out['specs'], out['result']):
            line += ' | {}{} {}>{}{} {} car {:.2f}{}{} ped {:.2f} turn {:.1f} brake {:.1f} stood {:.1f} {}'.format(
                s['role'], '(run)' if s['runner'] else '', s['start'], s['end'], '+via' if s['via'] else '', r['status'], r['car_gap'],
                ' HIT {:.1f}m/s'.format(r['hit_speed']) if r['hit'] else '',
                ' (PED INTO CAR {})'.format(r['ped_into_car']) if r['ped_into_car'] else '', r['ped_gap'], r['turn'],
                r['brake'], r['in_way_stood'], ','.join(sorted(set(r['events']))))
        print(line, flush=True)
        if n in gif_cells and args.gif:
            os.makedirs(args.gif, exist_ok=True)
            gif(os.path.join(args.gif, 'n{:03d}_k{}_{}.gif'.format(n, args.k, args.car)), frames, walk_map, specs, parked,
                'n{} k{} {}'.format(n, args.k, args.car))
            sheet(os.path.join(args.gif, 'n{:03d}_k{}_{}.png'.format(n, args.k, args.car)), frames, walk_map, specs, parked,
                  'n{} k{} {}'.format(n, args.k, args.car))
    peds = [r for row in rows for r in row['result']]
    print('scenes {} pedestrians {} | deadlocks {} | arrived {} held_up {} still walking {} | car gap < 0: {} | '
          'ped into car: {} | ped gap < 0: {} | max turn {:.1f} rad/s | max brake {:.1f} m/s2 | crossing pedestrians {}/{}'.format(
              len(rows), len(peds), sum(r['deadlock'] for r in rows), sum(p['status'] == 'arrived' for p in peds),
              sum(p['status'] == 'held_up' for p in peds), sum(p['mode'] == 'walking' for p in peds),
              sum(p['car_gap'] < 0 for p in peds), sum(p['ped_into_car'] > 0 for p in peds), sum(p['ped_gap'] < 0 for p in peds),
              max([p['turn'] for p in peds]+[0.]), max([p['brake'] for p in peds]+[0.]),
              sum(s['crosses'] for row in rows for s in row['specs']), len(peds)))
    oc = {o: sum(r['outcome'] == o for r in rows) for o in ('parked', 'stuck', 'timeout')}
    extra = [r['finished']-r['drive'] for r in rows if r['outcome'] == 'parked']
    print('  outcome (car {}): parked {} stuck {} timeout {} | of the parked: wait added median {:.1f} s, mean {:.1f} s, '
          'longest hold median {:.1f} s'.format(args.car, oc['parked'], oc['stuck'], oc['timeout'],
          float(np.median(extra)) if extra else 0., float(np.mean(extra)) if extra else 0.,
          float(np.median([r['held_max'] for r in rows])) if rows else 0.))
    roles = sorted({s['role'] for row in rows for s in row['specs']})
    for role in roles:
        part = [(s, r) for row in rows for s, r in zip(row['specs'], row['result']) if s['role'] == role]
        print('  {:<8} {:>3} | hit by the car {:>3} | within 1 m of the car {:>3} | within 0.3 m {:>3} | arrived {:>3} | '
              'never set off {:>3} | never within 2 m {:>3}'.format(
            role, len(part), sum(r['hit'] for _, r in part), sum(r['car_gap'] < 1. for _, r in part),
            sum(r['car_gap'] < .3 for _, r in part), sum(r['status'] == 'arrived' for _, r in part),
            sum(not r['set_off'] for _, r in part), sum(r['car_gap'] >= 2. for _, r in part)))
    print('  all      {:>3} | hit {:>3} | never set off {:>3} | never within 2 m {:>3}'.format(
        len(peds), sum(p['hit'] for p in peds), sum(not p['set_off'] for p in peds), sum(p['car_gap'] >= 2. for p in peds)))
    if args.json:
        json.dump(rows, open(args.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
