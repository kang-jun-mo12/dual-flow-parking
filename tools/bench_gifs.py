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

KOREAN = {'success': '성공', 'parked_outside': '목표 칸 밖 정차', 'collision': '충돌', 'stuck': '정체', 'timeout': '시간 초과'}
# --korean: the scene and the result in the file name
CASE_KO = {'along': '측면통과보행자', 'cross': '횡단보행자', 'head_on': '정면접근보행자',
           'behind': '후방접근보행자', 'prop': '정적장애물', 'prop_cross': '정적장애물+횡단보행자'}


def korean_name(r, folder):
    v = verdict(r)
    if v == 'success':
        head = '성공_%.1f초%s' % (r['time'], '' if r['time'] <= 30. else '(30초초과)')
    elif v == 'collision':
        what = '보행자' if any('walker' in str(c) for c in r['collisions']) else \
            '연석' if any('sidewalk' in str(c) for c in r['collisions']) else '차량' if any('vehicle' in str(c) for c in r['collisions']) else '물체'
        head = '실패_%s와충돌%s' % (what, '(차정지중)' if r.get('stood') else '')
    else:
        head = '실패_' + KOREAN.get(v, v).replace(' ', '')
    return '%s_%s_칸%d_n%02d.gif' % (head, CASE_KO.get(r['kind'], r['kind']), r['slot'], r['n'])


def verdict(r):
    if r['outcome'] == 'parked':
        return 'success' if r.get('in_box') else 'parked_outside'
    return r['outcome']


def note(r):
    v = verdict(r)
    text = KOREAN.get(v, v)
    if v == 'success':
        text += ' %.1f s%s' % (r['time'], '' if r['time'] <= 30. else ' (30 s 넘음)')
    elif v == 'collision':
        what = ', '.join(sorted(set(str(c) for c in r['collisions'])))[:60]
        text += ' (%s%s)' % (what, ', 차 정지 중' if r.get('stood') else '')
    elif r.get('reason'):
        text += ' (%s)' % str(r['reason'])[:60]
    return '결과: ' + text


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
    ap.add_argument('--korean', action='store_true', help='Korean file names: result, scene, slot, episode')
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
        name = korean_name(r, d) if a.korean else '%s_%s_%s.gif' % (r['kind'], verdict(r), os.path.basename(d))
        r['gif'], r['folder'] = name, d
        if not os.path.exists(os.path.join(a.out, name)):
            jobs.append([sys.executable, tool, d, os.path.join(a.out, name), '--note',
                         ('장면: %s · ' % CASE_KO.get(r['kind'], r['kind']) if a.korean else '')+note(r)])

    def run(cmd):
        p = subprocess.run(cmd, capture_output=True, text=True)
        return cmd[3], p.returncode, (p.stderr or '')[-300:]

    with cf.ThreadPoolExecutor(a.jobs) as pool:
        for k, (path, code, err) in enumerate(pool.map(run, jobs)):
            print('%d/%d %s %s' % (k+1, len(jobs), os.path.basename(path), 'ok' if code == 0 else 'FAILED '+err), flush=True)

    order = {'collision': 0, 'stuck': 1, 'timeout': 2, 'parked_outside': 3, 'success': 4}
    rows.sort(key=lambda r: (order.get(verdict(r), 0), bench_summary.KINDS.index(r['kind']) if r['kind'] in bench_summary.KINDS else 9, r['n']))
    ok = sum(verdict(r) == 'success' for r in rows)
    head = '%s: 성공 %d/%d, 30 s 안 %d' % (a.run, ok, len(rows), sum(verdict(r) == 'success' and r['time'] <= 30. for r in rows))
    cards = []
    for r in rows:
        v = verdict(r)
        cmp = ''
        if r['n'] in other:
            o = other[r['n']]
            cmp = '<div class="cmp">비교 run: %s</div>' % html.escape(note(o)[4:])
        cards.append('<div class="card %s" data-v="%s" data-k="%s"><div class="t">n %d · %s · 칸 %d · %s</div>%s'
                     '<img loading="lazy" src="%s"></div>' % (
                         'bad' if v != 'success' else 'good', v, r['kind'], r['n'], r['kind'], r['slot'], html.escape(note(r)[4:]), cmp,
                         html.escape(urllib.parse.quote(r['gif']))))
    kinds = ''.join('<option>%s</option>' % k for k in bench_summary.KINDS)
    page = '''<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>벤치마크 GIF</title>
<style>body{font-family:'Malgun Gothic',sans-serif;margin:16px;background:#fafafa}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(480px,1fr));gap:12px}
.card{background:#fff;border:2px solid #ccc;border-radius:6px;padding:6px}.card.bad{border-color:#d62728}.card.good{border-color:#2ca02c}
.card img{width:100%%}.t{font-weight:bold;margin-bottom:4px}.cmp{color:#666;font-size:13px}
.bar{position:sticky;top:0;background:#fafafa;padding:8px 0;z-index:1}</style></head><body>
<h2>%s</h2><div class="bar">결과 <select id="v"><option value="">전체</option><option value="fail">실패만</option><option value="success">성공만</option></select>
장면 <select id="k"><option value="">전체</option>%s</select> <span id="c"></span></div>
<div class="grid">%s</div>
<script>function f(){var v=document.getElementById('v').value,k=document.getElementById('k').value,n=0;
document.querySelectorAll('.card').forEach(function(c){var s=(!v||(v=='fail'?c.dataset.v!='success':c.dataset.v==v))&&(!k||c.dataset.k==k);
c.style.display=s?'':'none';if(s)n++});document.getElementById('c').textContent=n+'개'}
document.getElementById('v').onchange=f;document.getElementById('k').onchange=f;f()</script></body></html>''' % (
        html.escape(head), kinds, '\n'.join(cards))
    open(os.path.join(a.out, 'index.html'), 'w', encoding='utf-8').write(page)
    print(head)
    print('index', os.path.join(a.out, 'index.html'))


if __name__ == '__main__':
    main()
