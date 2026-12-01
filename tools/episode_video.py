"""A recorded episode as a top-down animation (GIF) from what the run stored, no rerun:
the perceived static BEV (steps.npz, what the safety check and the arbiter saw), the perceived people, the true parked
cars / props / walkers (meta.json, frames.json), the car coloured by who drives, the Flow's intent and the teacher's label.
usage: python tools/episode_video.py EPISODE_DIR OUT.gif [--fps 10] [--every 1]
"""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon, Rectangle
import numpy as np

plt.rcParams['font.family'] = 'DejaVu Sans'
plt.rcParams['axes.unicode_minus'] = False
INTENTS = ('stage', 'wait', 'forward_left', 'forward_right', 'back_left', 'back_right', 'back_away', 'forward_away')
NAME = {'stage': 'go to staging', 'wait': 'wait', 'forward_left': 'forward, pass left', 'forward_right': 'forward, pass right',
        'back_left': 'back, to the left', 'back_right': 'back, to the right', 'back_away': 'back away', 'forward_away': 'move forward away',
        'parking': 'parking'}
COLOR = {'stage': '#4C78A8', 'wait': '#E45756', 'forward_left': '#72B7B2', 'forward_right': '#17BECF', 'back_left': '#B279A2',
         'back_right': '#FF9DA6', 'back_away': '#F58518', 'forward_away': '#9D755D', 'parking': '#2CA02C', 'how_flow': '#4C78A8', 'how_evade': '#F58518', 'how_short': '#B279A2', 'how_stand': '#E45756'}
HALF_L, HALF_W = 2.4, 1.08
HOW = {'flow': 'first safe candidate', 'evade': 'evade first', 'short': 'short-term safe candidate', 'stand': 'stop'}
# a walker out of the scene waits far from the lot (x 232 or 240; the lot is x 264..304)
OUT_X = 255.
LEFT_SECONDS = 2.     # how long the spot a walker left from stays marked
GHOST_M = 1.5         # a perceived person this far from every true walker is a held track
LABEL_BOX = dict(boxstyle='round,pad=.15', fc='white', ec='none', alpha=.8)


def in_scene(w):
    return w[0] > OUT_X


def box(x, y, yaw_deg, length, width):
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    pts = [(u, v) for u, v in ((length/2, width/2), (length/2, -width/2), (-length/2, -width/2), (-length/2, width/2))]
    return [(x+c*u-s*v, y+s*u+c*v) for u, v in pts]


def to_world(pose, xe, ye):
    a = math.radians(pose[2])
    c, s = math.cos(a), math.sin(a)
    return pose[0]+c*xe-s*ye, pose[1]+s*xe+c*ye


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('episode')
    ap.add_argument('out')
    ap.add_argument('--fps', type=float, default=10.)
    ap.add_argument('--every', type=int, default=1)
    ap.add_argument('--note', default='', help='a line under the title (the result, tools/bench_gifs.py)')
    ap.add_argument('--perceived', action='store_true',
                    help='also draw what the system perceived (static BEV, tracked people, forecast); by default only '
                         'the true car, people and scene')
    a = ap.parse_args()
    d = Path(a.episode)
    meta = json.loads((d/'meta.json').read_text())
    frames = json.loads((d/'frames.json').read_text())
    # a test run (no teacher) keeps no steps.npz / flow_decisions.npz: frames.json alone, every 0.2 s - no perceived
    # static mask, no forecast, the safety check's choice in place of the Flow's intent
    full = (d/'steps.npz').exists() and (d/'flow_decisions.npz').exists()
    if full:
        steps = dict(np.load(d/'steps.npz'))
        flow = np.load(d/'flow_decisions.npz', allow_pickle=True)
        ft, fi, fs = flow['t'], flow['student_intent'], flow['target_source']
    else:
        picked = frames[::2]
        steps = dict(t=np.array([q['t'] for q in picked]), pose=np.array([(q['x'], q['y'], q['yaw']) for q in picked]),
                     walkers=np.array([np.asarray(q.get('perceived') or np.zeros((3, 5)), float) for q in picked]))
        ft = fi = fs = np.zeros(0)
    T = steps['t']
    rows, cols = np.divmod(np.arange(320*200), 200)             # bev_truth grid: 320 x 200, 0.1 m, x 16 .. -16, y -10 .. 10
    xe_cells, ye_cells = 16.-(rows+.5)*.1, (cols+.5)*.1-10.

    def at_frame(t):
        return frames[min(len(frames)-1, int(round(t*10)))]

    def flow_at(t):
        k = np.searchsorted(ft, t+1e-6)-1
        if k < 0 or t-ft[k] > .25:
            return None, None
        return INTENTS[int(fi[k])], str(fs[k])

    # who drives and with what intent, for the timeline under the map
    labels = []
    for t in T:
        q = at_frame(t)
        name, _ = flow_at(t)
        labels.append('parking' if q['controller'] != 'flow' else (name or 'stage') if full else 'how_'+str(q.get('how') or 'flow'))

    # where and when each walker left the scene (in the scene one frame, out the next)
    left = []
    for before, after in zip(frames[:-1], frames[1:]):
        for wb, wa in zip(before['walkers'] or [], after['walkers'] or []):
            if in_scene(wb) and not in_scene(wa):
                left.append((after['t'], wb[0], wb[1]))

    poses = steps['pose']
    xs =np.concatenate([poses[:, 0], [p['x'] for p in meta['parked']]])
    ys = np.concatenate([poses[:, 1], [p['y'] for p in meta['parked']]])
    # the view: the car's track, the goal and the props (a run that stood far from the goal still shows it)
    vx = np.concatenate([poses[:, 0], [meta['goal'][0]], [p['x'] for p in meta.get('props', [])]])
    vy = np.concatenate([poses[:, 1], [meta['goal'][1]], [p['y'] for p in meta.get('props', [])]])
    cx, cy = (vx.min()+vx.max())/2, (vy.min()+vy.max())/2
    half = max(np.ptp(vx), np.ptp(vy))/2+7.

    fig = plt.figure(figsize=(9.6, 8.4), dpi=80)
    ax = fig.add_axes([.04, .2, .6, .74])
    side = fig.add_axes([.66, .2, .32, .74])
    strip = fig.add_axes([.04, .06, .94, .07])
    side.axis('off')
    # timeline
    for k, lab in enumerate(labels):
        strip.add_patch(Rectangle((T[k], 0), .2, 1, color=COLOR[lab], lw=0))
    strip.set_xlim(0, T[-1]+.2)
    strip.set_ylim(0, 1)
    strip.set_yticks([])
    strip.set_xlabel('time (s)  -  colour: avoidance intent / green: parking mode' if full else
                     'time (s)  -  blue: avoidance mode / safety filter: orange evade first, purple short-term safe, red stop / green: parking mode')
    cursor = strip.axvline(0, color='k', lw=2)

    def draw(k):
        ax.clear()
        t = float(T[k])
        q = at_frame(t)
        pose = poses[k]
        ax.set_xlim(cx-half, cx+half)
        ax.set_ylim(cy+half, cy-half)            # CARLA y to the right of x: y down keeps left and right
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for p in meta['parked']:
            ax.add_patch(Polygon(box(p['x'], p['y'], p['yaw'], p['length'], p['width']), closed=True, fc='#D9D9D9', ec='#999999', lw=.8))
        g = meta['goal']
        ax.add_patch(Polygon(box(g[0], g[1], math.degrees(g[2]), 5.2, 2.6), closed=True, fill=False, ec='#2CA02C', lw=1.5, ls='--'))
        for p in meta.get('props', []):
            ax.add_patch(Polygon(box(p['x'], p['y'], p['yaw'], p['length'], p['width']), closed=True, fc='#8C564B', ec='k', lw=.8))
        # perceived static BEV
        if full and a.perceived:
            bits = np.unpackbits(steps['static'][k])[:320*200].astype(bool)
            wx, wy = to_world(pose, xe_cells[bits], ye_cells[bits])
            ax.scatter(wx, wy, s=1.2, c='#1F77B4', alpha=.35, lw=0)
        # true walkers in the scene (on top), where one left the scene (for LEFT_SECONDS); with --perceived also the
        # perceived people (ego frame x, y, vx, vy, confidence): one with no true walker near it is the tracker
        # holding a person who is no longer there - drawn faded and dashed so it does not read as a person
        def label_at(x, y, dy):
            """a label beside a marker, on the side away from the car, dy m up (-) or down (+) on the picture"""
            side_ = -1. if x < pose[0] else 1.
            label_at.ha = 'right' if side_ < 0 else 'left'
            return x+side_*.7, y+dy
        real = [(w[0], w[1]) for w in q['walkers'] if in_scene(w)]
        for x, y in real:
            ax.add_patch(plt.Circle((x, y), .4, fc='#D62728', ec='white', lw=1.2, zorder=8))
        for when, x, y in left:
            if 0. <= t-when <= LEFT_SECONDS:
                ax.add_patch(plt.Circle((x, y), .4, fill=False, ec='#D62728', lw=1.4, ls='--', zorder=8))
                ax.text(*label_at(x, y, -.5), 'pedestrian left', color='#D62728', fontsize=8, ha=label_at.ha, va='center',
                        zorder=9, bbox=LABEL_BOX)
        ghosts = 0
        for w in steps['walkers'][k] if a.perceived else []:
            if w[4] > .5:
                px, py = to_world(pose, w[0], w[1])
                vx, vy = to_world((0., 0., pose[2]), w[2], w[3])
                ghost = all(math.hypot(px-x, py-y) > GHOST_M for x, y in real)
                ghosts += ghost
                style = dict(alpha=.45, ls='--') if ghost else dict(alpha=1., ls='-')
                ax.add_patch(plt.Circle((px, py), .4, fill=False, ec='#FF7F0E', lw=2, zorder=6, **style))
                if math.hypot(vx, vy) > .2:
                    ax.arrow(px, py, vx, vy, color='#FF7F0E', width=.06, zorder=6, alpha=style['alpha'])
                if ghost:
                    ax.text(*label_at(px, py, .5), 'held track', color='#C05A00', fontsize=8, ha=label_at.ha, va='center',
                            zorder=9, bbox=LABEL_BOX)
        # trail, forecast, car
        ax.plot(poses[:k+1, 0], poses[:k+1, 1], color='#555555', lw=1)
        if full and a.perceived:
            f = steps['forecast'][k]
            fw = np.array([to_world(pose, u, v) for u, v, _ in f])
            ax.plot(fw[:, 0], fw[:, 1], ':', color='k', lw=1.2)
        driver = labels[k]
        ax.add_patch(Polygon(box(pose[0], pose[1], pose[2], 2*HALF_L, 2*HALF_W), closed=True,
                             fc=COLOR[driver], ec='k', lw=1.2, alpha=.9, zorder=4))
        nose = to_world(pose, HALF_L, 0.)
        ax.plot([pose[0], nose[0]], [pose[1], nose[1]], 'k-', lw=2, zorder=5)
        ax.set_title('%s  %s  (slot %d)%s' % (meta['name'], meta.get('case'), meta['slot'], '\n'+a.note if a.note else ''), fontsize=11)
        # side panel
        side.clear()
        side.axis('off')
        intent, teacher = flow_at(t)
        lines = [('t = %.1f s' % t, 14, 'k'),
                 ('speed %.1f km/h   %s' % (abs(q['speed'])*3.6, 'reverse' if q['reverse'] else 'forward'), 11, 'k'),
                 ('driving: %s' % ('avoidance mode' if q['controller'] == 'flow' else 'parking mode'), 12, COLOR[driver]),
                 ('', 6, 'k')]
        if q['controller'] == 'flow' and not full:
            lines += [('safety filter: %s' % HOW.get(q.get('how'), '-'), 12, COLOR[driver])]
        if q['controller'] == 'flow' and full and a.perceived:
            lines += [('avoidance intent: %s' % NAME.get(intent or '', '-'), 12, COLOR.get(intent, 'k')),
                      ('safety filter: %s' % HOW.get(q.get('how'), '-'), 10, 'k'),
                      ('(expert label, for reference: %s)' % (teacher or '-'), 9, '#777777')]
        if a.perceived:
            gate = q.get('gate') or {}
            if gate.get('arbiter'):
                lines += [('', 6, 'k'), ('conflict risk P(pedestrian) %.2f  P(obstacle) %.2f' % tuple(gate['arbiter']), 10, 'k')]
            people = 'pedestrians: %d true, %d perceived' % (len(real), sum(1 for w in steps['walkers'][k] if w[4] > .5))
            lines += [('', 6, 'k'), (people+(' (%d held tracks)' % ghosts if ghosts else ''), 10, 'k')]
            legend = [('blue dots: obstacles seen by the cameras', 9, '#1F77B4'),
                      ('red circle: true pedestrian (dashed: where one left)', 9, '#D62728'),
                      ('orange circle, arrow: tracked pedestrian, velocity', 9, '#FF7F0E'),
                      ('faint orange dashed: held track, no pedestrian', 9, '#C05A00'),
                      ('brown: static obstacle   grey: parked car', 9, '#8C564B'), ('green dashed: goal slot   black dotted: forecast', 9, '#2CA02C')]
        else:
            lines += [('', 6, 'k'), ('pedestrians: %d' % len(real), 11, '#D62728')]
            legend = [('red circle: pedestrian (dashed: where one left)', 9, '#D62728'), ('grey line: the path of the car', 9, '#555555'),
                      ('brown: static obstacle   grey: parked car', 9, '#8C564B'), ('green dashed: goal slot', 9, '#2CA02C')]
        lines += [('', 6, 'k'), ('legend', 10, 'k')]+legend
        y = .98
        for text, size, color in lines:
            side.text(0, y, text, fontsize=size, color=color, va='top', transform=side.transAxes)
            y -= .022+size*.0042
        cursor.set_xdata([t, t])
        return []

    idx = list(range(0, len(T), a.every))
    anim = FuncAnimation(fig, draw, frames=idx, blit=False)
    anim.save(a.out, writer=PillowWriter(fps=a.fps))
    print('saved', a.out, len(idx), 'frames')


if __name__ == '__main__':
    main()
