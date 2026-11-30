"""Every episode of a benchmark run as one CSV row (tools/bench_summary.py's reading of the run): episode, goal slot,
start, case, outcome, success, time, pose errors, what it collided with, whether the car stood then, the share of
the time the avoidance policy drove, the nearest pedestrian.
usage: python tools/export_episodes.py RUN_FOLDER OUT.csv"""
import contextlib
import csv
import io
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bench_summary  # noqa: E402

FIELDS = ('episode', 'slot', 'start', 'case', 'outcome', 'success', 'time_s', 'error_along_m', 'error_across_m',
          'yaw_error_deg', 'collided_with', 'car_standing_at_collision', 'avoidance_share', 'nearest_pedestrian_m')


def main():
    run, out = sys.argv[1], sys.argv[2]
    with contextlib.redirect_stdout(io.StringIO()):
        rows = [r for r in bench_summary.load(run) if r['outcome'] != 'skipped']
    rnd = lambda v, k=3: '' if v is None else round(float(v), k)  # noqa: E731
    with open(out, 'w', newline='', encoding='utf-8') as stream:
        w = csv.writer(stream)
        w.writerow(FIELDS)
        for r in sorted(rows, key=lambda r: r['n']):
            ok = r['outcome'] == 'parked' and bool(r.get('in_box'))
            hit = r['outcome'] == 'collision'
            w.writerow([r['n'], r['slot'], r['start'], r['kind'], r['outcome'] if ok or r['outcome'] != 'parked' else
                        'parked_outside', int(ok), rnd(r.get('time') if ok else None, 2), rnd(r.get('dx') if ok else None),
                        rnd(r.get('dy') if ok else None), rnd(r.get('yaw_error') if ok else None, 2),
                        ' '.join(r.get('collisions') or []), int(bool(r.get('stood'))) if hit else '',
                        rnd(r.get('flow_share'), 3), rnd(r.get('nearest'), 2)])
    print(out, len(rows), 'episodes')


if __name__ == '__main__':
    main()
