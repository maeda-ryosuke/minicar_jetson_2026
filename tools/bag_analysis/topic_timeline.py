#!/usr/bin/env python3
"""bagの各トピックが届いた時刻を、横軸を時間にして1行ずつ縦棒で並べる(ホストで実行)。

    python3 tools/bag_analysis/topic_timeline.py bags/<bag>
    python3 tools/bag_analysis/topic_timeline.py bags/<bag> --topics /odom /imu /amcl_pose --gap 0.3
    python3 tools/bag_analysis/topic_timeline.py bags/<bag> --start 20 --end 40

時刻は bag に記録された受信時刻(ros2 bag play が再生に使う時刻)で、横軸は bag 先頭からの秒。
メッセージの中身は読まない(デシリアライズしない)ので、大きい bag でも速い。
受信間隔が --gap 秒以上、かつそのトピックの周期(中央値)の --ratio 倍以上を「空白」として灰色の太線で示し、
一覧も出す(costmap のような低レートのトピックが常に空白扱いにならないように)。
出力は <出力先>(既定 tools/bag_analysis/out/<bagの名前>)/topic_timeline.png と topic_timeline.csv(トピックごとの件数・周期・最大の空白)。
"""
import argparse
import csv
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'Noto Sans CJK TC', 'sans-serif']
import numpy as np
import rosbag2_py

INK, MUTED = '#0b0b0b', '#52514e'
C_MARK, C_GAP_MARK, C_GAP = '#2a78d6', '#e34948', '#8a8984'


def read_times(bag, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    t0 = r.get_metadata().starting_time.nanoseconds * 1e-9
    names = [t.name for t in r.get_all_topics_and_types()]
    if topics:
        missing = [t for t in topics if t not in names]
        if missing:
            print('bag に無いトピック:', ' '.join(missing))
        names = [t for t in topics if t in names]
        r.set_filter(rosbag2_py.StorageFilter(topics=names))
    times = {n: [] for n in names}
    while r.has_next():
        topic, _, t = r.read_next()
        times[topic].append(t * 1e-9)
    return t0, {k: np.array(v) for k, v in times.items()}


def gaps_of(v, gap, ratio):
    """空白の始まりの添字と、そのトピックのしきい値。"""
    g = np.diff(v)
    if len(g) == 0:
        return g, np.array([], int), gap
    th = max(gap, ratio * np.median(g))
    return g, np.where(g >= th)[0], th


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--topics', nargs='+', default=[], help='並べるトピック(既定: 全部、この順に並べる)')
    ap.add_argument('--gap', type=float, default=0.3, help='これ以上の空白[s]を太線で示す')
    ap.add_argument('--ratio', type=float, default=3.0, help='周期(中央値)のこの倍数未満は空白にしない')
    ap.add_argument('--start', type=float, default=None, help='表示の開始[s](bag先頭から)')
    ap.add_argument('--end', type=float, default=None, help='表示の終了[s](bag先頭から)')
    ap.add_argument('--out', default='', help='出力先(既定 tools/bag_analysis/out/<bagの名前>)')
    a = ap.parse_args()

    t0, times = read_times(a.bag, a.topics)
    nonempty = [v for v in times.values() if len(v)]
    if not nonempty:
        raise SystemExit('メッセージがありません')
    t1 = max(v[-1] for v in nonempty)
    names = list(times) if a.topics else sorted(times)
    lo = 0.0 if a.start is None else a.start
    hi = t1 - t0 if a.end is None else a.end

    out = Path(a.out) if a.out else Path(__file__).resolve().parent / 'out' / Path(a.bag).resolve().name
    out.mkdir(parents=True, exist_ok=True)

    rows = []
    fig, ax = plt.subplots(figsize=(13, 0.9 + 0.34 * len(names)))
    for k, n in enumerate(names):
        v = times[n] - t0
        g, big, th = gaps_of(v, a.gap, a.ratio)
        rows.append(dict(topic=n, count=len(v),
                         first=f'{v[0]:.2f}' if len(v) else '', last=f'{v[-1]:.2f}' if len(v) else '',
                         median_period_ms=f'{np.median(g) * 1000:.1f}' if len(g) else '',
                         max_gap=f'{g.max():.2f}' if len(g) else '',
                         max_gap_at=f'{v[g.argmax()]:.2f}' if len(g) else '',
                         gap_threshold=f'{th:.2f}', gaps=len(big)))
        shown = v[(v >= lo) & (v <= hi)]
        ax.plot(shown, np.full(len(shown), k), '|', ms=8, mew=0.6,
                color=C_GAP_MARK if len(big) else C_MARK, alpha=0.7)
        for i in big:
            ax.plot([v[i], v[i + 1]], [k, k], '-', color=C_GAP, lw=3.5, alpha=0.45, solid_capstyle='butt')
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels([f'{n} ({r["count"]})' for n, r in zip(names, rows)], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(lo, hi)
    ax.grid(axis='x', color='#e6e5e0', lw=0.6)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    start = datetime.fromtimestamp(t0).strftime('%Y-%m-%d %H:%M:%S')
    ax.set_xlabel(f'bag 先頭からの時間 [s](先頭 {start}、縦棒: 受信、灰色の太線: 空白 = {a.gap:g}s 以上かつ'
                  f'周期の {a.ratio:g} 倍以上、赤: 空白のあるトピック)', color=MUTED)
    ax.set_title(Path(a.bag).name, color=INK, loc='left')
    fig.tight_layout()
    fig.savefig(out / 'topic_timeline.png', dpi=110)

    with open(out / 'topic_timeline.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    print(f'先頭 {start}  最後のメッセージ {t1 - t0:.1f}s')
    print(f'{"topic":45s} {"件数":>6s} {"周期ms":>7s} {"最大空白s":>9s} {"(時刻)":>8s} {"空白数":>6s}')
    for r in rows:
        print(f'{r["topic"]:45s} {r["count"]:6d} {r["median_period_ms"]:>7s} {r["max_gap"]:>9s} '
              f'{r["max_gap_at"]:>8s} {r["gaps"]:6d}')
    for n in names:
        v = times[n] - t0
        g, big, _ = gaps_of(v, a.gap, a.ratio)
        if len(big):
            more = f' ...ほか {len(big) - 30} 件' if len(big) > 30 else ''
            print(f'{n}: ' + ', '.join(f'{v[i]:.2f}+{g[i]:.2f}s' for i in big[:30]) + more)
    print('->', out / 'topic_timeline.png')


if __name__ == '__main__':
    main()
