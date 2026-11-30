"""The README of a folder of benchmark GIFs (tools/bench_gifs.py --korean): one table per case, every episode with its
result and its GIF. File names: RESULT_..._CASE_칸SLOT_nEPISODE.gif.
usage: python tools/bench_gallery.py GIF_FOLDER [--weather same]"""
import argparse
import glob
import os
import re
import urllib.parse

CASES = [('측면통과보행자', '측면 통과 보행자'), ('횡단보행자', '횡단 보행자'), ('정면접근보행자', '정면 접근 보행자'),
         ('후방접근보행자', '후방 접근 보행자'), ('정적장애물+횡단보행자', '정적 장애물 + 횡단 보행자'), ('정적장애물', '정적 장애물')]
ORDER = ['측면통과보행자', '횡단보행자', '정면접근보행자', '후방접근보행자', '정적장애물', '정적장애물+횡단보행자']
NAME = dict(CASES)

HEAD = """# 벤치마크 96회 주행 영상

날씨 {weather}에서 최종 시스템이 주행한 96회입니다. 실제 주행 기록(`frames.json`, `meta.json`)을 위에서 내려다본 그림으로 다시 그렸습니다.

- 차 색: 초록은 주차 주행, 파랑은 회피 주행입니다. 주황·보라·빨강은 후보 동작 안전 필터가 다른 후보를 고르거나 정지시킨 순간입니다.
- 시뮬레이터에 기록된 실제 차와 실제 보행자의 움직임만 그렸습니다. 시스템이 인식한 결과는 표시하지 않습니다.
- 빨간 원은 보행자입니다. 보행자는 장면을 떠나지 않고, 직선을 다 걸으면 주차장 바깥쪽으로 계속 걸어 나갑니다(화면 밖으로 나갈 수 있습니다).
- 회색 선은 차가 지나온 경로, 갈색은 정적 장애물, 회색 상자는 주차 차량, 초록 점선은 목표 칸입니다.
- 아래 막대는 시간에 따라 누가 운전했는지 보여 줍니다.

전체 성공 {ok}/{total}. 파일 이름은 `결과_사례_칸번호_에피소드번호.gif`입니다.
"""


def parse(name):
    m = re.match(r'(.+)_칸(\d+)_n(\d+)\.gif$', name)
    head, slot, n = m.group(1), int(m.group(2)), int(m.group(3))
    case = next(c for c in sorted(NAME, key=len, reverse=True) if head.endswith('_'+c))
    result = head[:-len(case)-1]
    if result.startswith('성공_'):
        text = '성공 {} s'.format(result[3:].replace('초', ''))
    else:
        text = result.replace('_', ' ').replace('실패 ', '실패: ')
    return dict(name=name, n=n, slot=slot, case=case, ok=result.startswith('성공'), text=text)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--weather', default='same')
    a = ap.parse_args()
    rows = [parse(os.path.basename(p)) for p in glob.glob(os.path.join(a.folder, '*.gif'))]
    lines = [HEAD.format(weather=a.weather, ok=sum(r['ok'] for r in rows), total=len(rows))]
    for case in ORDER:
        part = sorted((r for r in rows if r['case'] == case), key=lambda r: r['n'])
        lines += ['## {} ({}/{})'.format(NAME[case], sum(r['ok'] for r in part), len(part)), '',
                  '| 에피소드 | 결과 | 영상 |', '|---|---|---|']
        for r in part:
            lines.append('| n{:02d} · 칸 {} | {} | <img src="{}" width="420"> |'.format(
                r['n'], r['slot'], r['text'], urllib.parse.quote(r['name'])))
        lines.append('')
    open(os.path.join(a.folder, 'README.md'), 'w', encoding='utf-8', newline='\n').write('\n'.join(lines))
    print('README.md', len(rows), 'GIFs')


if __name__ == '__main__':
    main()
