"""Every episode of a benchmark run as a top-down GIF (tools/episode_video.py) plus an index.html to look through them.
The result (bench_summary.py's terms) is in each GIF's title, its file
name and the index; failures first. A cell driven more than once counts with its last attempt, as in bench_summary.
usage: python tools/bench_gifs.py RUN_FOLDER OUT_FOLDER [--jobs 4] [--compare OTHER_RUN_FOLDER]"""
import argparse
import concurrent.futures as cf
import glob
import html
import json
import os
import subprocess
import sys
import urllib.parse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bench_summary  # noqa: E402

RESULT = {'success': 'success', 'parked_outside': 'parked outside the goal', 'collision': 'collision', 'stuck': 'stuck',
          'timeout': 'timeout'}
CASE = {'along': 'side-passing pedestrian', 'cross': 'crossing pedestrian', 'head_on': 'head-on pedestrian',
        'behind': 'pedestrian from behind', 'prop': 'static obstacle', 'prop_cross': 'static obstacle + crossing pedestrian'}
# --named: the result, the scene, the slot and the episode in the file name (tools/bench_gallery.py reads them back)
CASE_FILE = {'along': 'side-passing', 'cross': 'crossing', 'head_on': 'head-on', 'behind': 'from-behind',
             'prop': 'obstacle', 'prop_cross': 'obstacle+crossing'}


def readable_name(r, folder):
    v = verdict(r)
    if v == 'success':
        head = 'success_%.1fs' % r['time']
    elif v == 'collision':
        what = 'pedestrian' if any('walker' in str(c) for c in r['collisions']) else \
            'curb' if any('sidewalk' in str(c) for c in r['collisions']) else 'vehicle' if any('vehicle' in str(c) for c in r['collisions']) else 'object'
        head = 'fail_hit-%s%s' % (what, '-car-standing' if r.get('stood') else '')
    else:
        head = 'fail_' + RESULT.get(v, v).replace(' ', '-')
    return '%s_%s_slot%d_n%02d.gif' % (head, CASE_FILE.get(r['kind'], r['kind']), r['slot'], r['n'])


def verdict(r):
    if r['outcome'] == 'parked':
        return 'success' if r.get('in_box') else 'parked_outside'
    return r['outcome']


def note(r):
    v = verdict(r)
    text = RESULT.get(v, v)
    if v == 'success':
        text += ' %.1f s' % r['time']
    elif v == 'collision':
        what = ', '.join(sorted(set(str(c) for c in r['collisions'])))[:60]
        text += ' (%s%s)' % (what, ', car standing' if r.get('stood') else '')
    elif r.get('reason'):
        text += ' (%s)' % str(r['reason'])[:60]
    return 'result: ' + text


def folders(run):
    """n -> the folder of its last attempt (bench_summary's rule)"""
    best = {}
    for path in sorted(glob.glob(run.rstrip('/')+'/ep*/meta.json')):
        m = json.load(open(path, encoding='utf-8'))
        if m['n'] not in best or m.get('attempt', 0) >= best[m['n']][0]:
            best[m['n']] = (m.get('attempt', 0), os.path.dirname(path))
    return {n: d for n, (_, d) in best.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('out')
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--compare', help='another run of the same cells: its result per episode in the index')
    ap.add_argument('--named', action='store_true', help='readable file names: result, scene, slot, episode')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rows = [r for r in bench_summary.load(a.run) if r['outcome'] != 'skipped']
    where = folders(a.run)
    other = {}
    if a.compare:
        other = {r['n']: r for r in bench_summary.load(a.compare) if r['outcome'] != 'skipped'}
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'episode_video.py')
    jobs = []
    for r in rows:
        d = where[r['n']]
        name = readable_name(r, d) if a.named else '%s_%s_%s.gif' % (r['kind'], verdict(r), os.path.basename(d))
        r['gif'], r['folder'] = name, d
        if not os.path.exists(os.path.join(a.out, name)):
            jobs.append([sys.executable, tool, d, os.path.join(a.out, name), '--note',
                         ('scene: %s · ' % CASE.get(r['kind'], r['kind']) if a.named else '')+note(r)])

    def run(cmd):
        p = subprocess.run(cmd, capture_output=True, text=True)
        return cmd[3], p.returncode, (p.stderr or '')[-300:]

    with cf.ThreadPoolExecutor(a.jobs) as pool:
        for k, (path, code, err) in enumerate(pool.map(run, jobs)):
            print('%d/%d %s %s' % (k+1, len(jobs), os.path.basename(path), 'ok' if code == 0 else 'FAILED '+err), flush=True)

    order = {'collision': 0, 'stuck': 1, 'timeout': 2, 'parked_outside': 3, 'success': 4}
    rows.sort(key=lambda r: (order.get(verdict(r), 0), bench_summary.KINDS.index(r['kind']) if r['kind'] in bench_summary.KINDS else 9, r['n']))
    ok = sum(verdict(r) == 'success' for r in rows)
    head = '%s: success %d/%d' % (a.run, ok, len(rows))
    cards = []
    for r in rows:
        v = verdict(r)
        cmp = ''
        if r['n'] in other:
            o = other[r['n']]
            cmp = '<div class="cmp">compared run: %s</div>' % html.escape(note(o)[len('result: '):])
        cards.append('<div class="card %s" data-v="%s" data-k="%s"><div class="t">n %d · %s · slot %d · %s</div>%s'
                     '<img loading="lazy" src="%s"></div>' % (
                         'bad' if v != 'success' else 'good', v, r['kind'], r['n'], r['kind'], r['slot'], html.escape(note(r)[len('result: '):]), cmp,
                         html.escape(urllib.parse.quote(r['gif']))))
    kinds = ''.join('<option>%s</option>' % k for k in bench_summary.KINDS)
    page = '''<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Benchmark GIFs</title>
<style>body{font-family:sans-serif;margin:16px;background:#fafafa}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(480px,1fr));gap:12px}
.card{background:#fff;border:2px solid #ccc;border-radius:6px;padding:6px}.card.bad{border-color:#d62728}.card.good{border-color:#2ca02c}
.card img{width:100%%}.t{font-weight:bold;margin-bottom:4px}.cmp{color:#666;font-size:13px}
.bar{position:sticky;top:0;background:#fafafa;padding:8px 0;z-index:1}</style></head><body>
<h2>%s</h2><div class="bar">result <select id="v"><option value="">all</option><option value="fail">failures</option><option value="success">successes</option></select>
scene <select id="k"><option value="">all</option>%s</select> <span id="c"></span></div>
<div class="grid">%s</div>
<script>function f(){var v=document.getElementById('v').value,k=document.getElementById('k').value,n=0;
document.querySelectorAll('.card').forEach(function(c){var s=(!v||(v=='fail'?c.dataset.v!='success':c.dataset.v==v))&&(!k||c.dataset.k==k);
c.style.display=s?'':'none';if(s)n++});document.getElementById('c').textContent=n+' shown'}
document.getElementById('v').onchange=f;document.getElementById('k').onchange=f;f()</script></body></html>''' % (
        html.escape(head), kinds, '\n'.join(cards))
    open(os.path.join(a.out, 'index.html'), 'w', encoding='utf-8').write(page)
    print(head)
    print('index', os.path.join(a.out, 'index.html'))


if __name__ == '__main__':
    main()
