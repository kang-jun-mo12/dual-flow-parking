"""Results of the obstacle benchmark on the DDP frame (drive.py --walkers ddpobs, or the random-route pedestrians of
--walkers sfmrand, whose case is the pedestrians' roles joined by '+'), in the DDP evaluator's terms.
  success       the run ended parked (1 s settled) in the DDP evaluator's goal box: |dx| <= 1 m, |dy| <= 0.6 m, yaw error
                <= 10 deg (actor origin against the slot spot)
  within 30 s   the same, reached by the DDP evaluator's 30 s limit (the benchmark's own limit is the run's, 90 s)
  collision     with what, and whether the car stood (< 0.2 m/s) when it happened (a walker that walks into a standing car)
  nearest       the least distance between the car's centre and a walker's over the episode
A cell driven more than once (a skip drawn again, _aN) counts with its last attempt.
usage: python tools/bench_summary.py RUN_FOLDER [RUN_FOLDER ...] [--cells]"""
import collections
import glob
import json
import math
import os
import sys

KINDS = ('along', 'cross', 'head_on', 'behind', 'prop', 'prop_cross', 'two_walkers', 'multi_walkers')


def load(run):
    rows = {}
    for path in sorted(glob.glob(run.rstrip('/')+'/ep*/meta.json')):
        try:
            m = json.load(open(path, encoding='utf-8'))
        except Exception:
            continue
        r = m['result']
        kind = m.get('case')
        if m.get('walker_scene') == 'sfmrand':      # random-route pedestrians: each pedestrian's role, joined by '+'
            kind = '+'.join(s['role'] for s in ((m.get('scenario') or {}).get('hardcore') or {}).get('sfm') or [])
        row = dict(n=m['n'], slot=m['slot'], start=m['start_index'], kind=kind, outcome=r['outcome'], reason=r.get('reason'),
                   time=r.get('time'), seconds=r.get('sim_seconds'), collisions=r.get('collisions', []), attempt=m.get('attempt', 0),
                   lost=(r.get('sources') or {}).get('lost', 0))
        frames = os.path.join(os.path.dirname(path), 'frames.json')
        if r['outcome'] != 'skipped' and os.path.exists(frames):
            fr = json.load(open(frames))
            last = fr[-1]
            gx, gy, _ = m['goal']
            yaw = last['yaw']
            near = [math.hypot(w[0]-f['x'], w[1]-f['y']) for f in fr for w in (f.get('walkers') or []) if abs(w[0]-232.) > 3. and abs(w[0]-240.) > 1.]
            row.update(dx=abs(last['x']-gx), dy=abs(last['y']-gy), yaw_error=min(abs(yaw) % 180, 180-abs(yaw) % 180),
                       flow_share=sum(f['controller'] == 'flow' for f in fr)/len(fr), stood=abs(last['speed']) < .2,
                       walker_hit=any('walker' in c for c in r.get('collisions', [])), nearest=min(near) if near else None)
            row['in_box'] = row['dx'] <= 1. and row['dy'] <= .6 and row['yaw_error'] <= 10.
        if row['n'] not in rows or row['attempt'] >= rows[row['n']]['attempt']:
            rows[row['n']] = row
    return [rows[n] for n in sorted(rows)]


def report(run, cells=False):
    rows = load(run)
    driven = [r for r in rows if r['outcome'] != 'skipped']
    skipped = [r for r in rows if r['outcome'] == 'skipped']
    ok = [r for r in driven if r['outcome'] == 'parked' and r.get('in_box')]
    ok30 = [r for r in ok if r['time'] is not None and r['time'] <= 30.]
    print('####', run)
    print('episodes', len(rows), 'driven', len(driven), 'skipped', [(r['n'], r['kind'], r['reason']) for r in skipped])
    print('outcomes', dict(collections.Counter(r['outcome'] for r in driven)))
    print('success (parked in the DDP goal box) {}/{} = {:.3f} | within the DDP 30 s {}/{} = {:.3f}'.format(
        len(ok), len(driven), len(ok)/max(len(driven), 1), len(ok30), len(driven), len(ok30)/max(len(driven), 1)))
    for kind in KINDS:
        part = [r for r in driven if r['kind'] == kind]
        good = [r for r in part if r in ok]
        times = [r['time'] for r in good]
        near = [r['nearest'] for r in part if r.get('nearest') is not None]
        print('  {:<11} {:>2}/{:<2} | within 30 s {:>2} | collisions {} (car standing {}) timeout {} stuck {} | mean time {:5.1f} s | nearest walker min {} mean {}'.format(
            kind, len(good), len(part), sum(t <= 30. for t in times), sum(r['outcome'] == 'collision' for r in part),
            sum(r['outcome'] == 'collision' and r.get('stood', False) for r in part), sum(r['outcome'] == 'timeout' for r in part),
            sum(r['outcome'] == 'stuck' for r in part), sum(times)/max(1, len(times)),
            '{:.2f}'.format(min(near)) if near else '-', '{:.2f}'.format(sum(near)/len(near)) if near else '-'))
    if ok:
        mean = lambda k: sum(r[k] for r in ok)/len(ok)       # noqa: E731
        print('successful: APE {:.2f} m (x {:.2f}, y {:.2f}), yaw error {:.2f} deg, time {:.1f} s, the Flow drove {:.0%}'.format(
            sum(math.hypot(r['dx'], r['dy']) for r in ok)/len(ok), mean('dx'), mean('dy'), mean('yaw_error'), mean('time'), mean('flow_share')))
    print('parked outside the goal box', [(r['n'], round(r['dx'], 2), round(r['dy'], 2), round(r['yaw_error'], 1)) for r in driven
                                           if r['outcome'] == 'parked' and not r.get('in_box')])
    print('failures', [(r['n'], r['slot'], r['start'], r['kind'], r['outcome'], r.get('seconds'), r['collisions']) for r in driven if r not in ok])
    if cells:
        for r in rows:
            print('  ep{:02d} slot {} start {} {:<11} {:<9} {} lost {}'.format(r['n'], r['slot'], r['start'], str(r['kind']), r['outcome'],
                                                                             '' if r.get('time') is None else '{:.1f}s'.format(r['time']), r['lost']))
    return rows


if __name__ == '__main__':
    for run in [a for a in sys.argv[1:] if not a.startswith('--')]:
        report(run, '--cells' in sys.argv)
