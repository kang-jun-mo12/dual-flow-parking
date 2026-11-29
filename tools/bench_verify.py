"""The obstacle benchmark's cases against the privileged teacher (run_benchmark.sh with ORACLE=1): a case is kept once the teacher,
driving with the simulator's truth, parks it in the DDP goal box without a collision. For every episode of the run:
  - parked in the box            -> its seed stays (the attempt that was driven is written to the table)
  - anything else / no placement -> the next seed (attempt + 1) goes into the table, the run's folders of that episode
                                    are moved to RUN/rejected/, and the episode is listed to be driven again
The table is repo/data/bench_rerolls.json (episode -> attempt; bench_scenes.case reads it).
usage: python tools/bench_verify.py RUN_FOLDER [--dry]      prints the episodes to drive again as a JSON list
       (then: ORACLE=1 ./run_benchmark.sh OUT WEATHER PORT that_list.json)"""
import glob
import json
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bench_summary

SEED = 910000
TABLE = os.path.join(HERE, '..', 'data', 'bench_rerolls.json')
run, dry = sys.argv[1].rstrip('/'), '--dry' in sys.argv
table = json.load(open(TABLE)) if os.path.exists(TABLE) else {}
rows = bench_summary.load(run)
seeds = {}
for path in glob.glob(run+'/ep*/meta.json'):
    m = json.load(open(path, encoding='utf-8'))
    if 'bench_seed' in m:
        seeds.setdefault(m['n'], []).append((m.get('attempt', 0), (m['bench_seed']-SEED-m['n'])//1000, os.path.dirname(path)))
again, kept = [], 0
for r in rows:
    tries = sorted(seeds.get(r['n'], []))
    total = tries[-1][1] if tries else int(table.get(str(r['n']), 0))
    good = r['outcome'] == 'parked' and r.get('in_box')
    if good:
        kept += 1
        if total:
            table[str(r['n'])] = total
        continue
    table[str(r['n'])] = total+1
    again.append(r['n'])
    print('rejected ep{:02d} slot {} start {} {} : {} {} (attempt {}) -> attempt {}'.format(
        r['n'], r['slot'], r['start'], r['kind'], r['outcome'], r.get('reason') or r['collisions'] or '', total, total+1))
    if not dry:
        os.makedirs(run+'/rejected', exist_ok=True)
        for _, t, folder in tries:
            shutil.move(folder, run+'/rejected/{}_t{}'.format(os.path.basename(folder), t))
missing = [n for n in range(96) if n not in {r['n'] for r in rows}]
print('kept', kept, 'rejected', len(again), 'not driven yet', missing)
if not dry:
    json.dump(table, open(TABLE, 'w'), indent=0, sort_keys=True)
    json.dump(again, open(run+'/again.json', 'w'))
print(json.dumps(again))
