#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实测全站仪延迟（user_rules.TS_LATENCY_S）：车沿直线走，比较全站仪轨迹和轮速推算的走过距离，找时间差。

MFILD 不带测量时刻，车上只能拿「收到时刻 − 延迟」当测量时刻；延迟估错了，车 1 m/s 时每 0.1 s 沿线错 10 cm（横向不受影响）。

做法：
1. 全站仪点（/ln160/field 的 t、东、北）拟合一条直线，投影成沿线距离 p(t_rx)；
2. 轮速（/wheel/odometry 的 t、speed）积分成走过的距离 s(t)；
3. 对每个候选延迟 τ，拟合 p(t_rx) = k·s(t_rx − τ) + c（k 吸收轮径误差，c 是起点），取残差最小的 τ。

**注意：只有匀速段测不出来**——匀速时 s(t − τ) = s(t) − v·τ，延迟和起点偏移 c 分不开。所以要包含起步加速、
刹车减速（或者变速）的直线段；工具会检查速度变化够不够，不够就拒绝给结果。
测出来的是「全站仪相对轮速」的延迟；轮速自己的时刻（/wheel/odometry 的 t，驱动器已按收到时刻扣过）不准的话会带进来。

用法（在有作业记录的电脑上；读 mcap 要 pip install mcap mcap-ros2-support）：
    python3 radar_system/tools/ts_latency.py ~/rtk/jobs/<作业目录>/seg00
    python3 radar_system/tools/ts_latency.py --csv ts.csv wheel.csv     # 自己导出的：t,east,north / t,speed
测完把结果填到 user_rules.TS_LATENCY_S。
"""
import argparse
import bisect
import csv
import glob
import json
import math
import os
import sys

MIN_SPEED_STD = 0.15        # 速度的标准差至少这么多（m/s），不然延迟和起点偏移分不开
MIN_POINTS = 50


def _fit_line(points):
    """(e, n) 点 → 直线方向单位向量（主方向）和中心。"""
    me = sum(p[0] for p in points) / len(points)
    mn = sum(p[1] for p in points) / len(points)
    see = sum((p[0] - me) ** 2 for p in points)
    snn = sum((p[1] - mn) ** 2 for p in points)
    sen = sum((p[0] - me) * (p[1] - mn) for p in points)
    ang = 0.5 * math.atan2(2 * sen, see - snn)
    return (math.cos(ang), math.sin(ang)), (me, mn)


def _odometer(wheel):
    """(t, speed) → 累计距离表 (t 列表, s 列表)，梯形积分。"""
    wheel = sorted(wheel)
    ts, ss = [wheel[0][0]], [0.0]
    for (t0, v0), (t1, v1) in zip(wheel, wheel[1:]):
        ts.append(t1)
        ss.append(ss[-1] + 0.5 * (v0 + v1) * (t1 - t0))
    return ts, ss


def _interp(ts, ss, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0 or i >= len(ts):
        return None
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1]) if ts[i] > ts[i - 1] else 0.0
    return ss[i - 1] + a * (ss[i] - ss[i - 1])


def estimate_latency(ts_points, wheel, tau_max=0.5, step=0.002):
    """ts_points：[(t_rx, east, north)]；wheel：[(t, speed)]，同一个单调时钟。
    返回 dict(latency_s, rms_m, scale, points, speed_std, curve=[(τ, rms)])；数据不够或速度没变化抛 ValueError。"""
    if len(ts_points) < MIN_POINTS:
        raise ValueError('全站仪点太少（%d 个，至少 %d）' % (len(ts_points), MIN_POINTS))
    if len(wheel) < MIN_POINTS:
        raise ValueError('轮速太少（%d 个）' % len(wheel))
    speeds = [v for _, v in wheel]
    mv = sum(speeds) / len(speeds)
    sd = math.sqrt(sum((v - mv) ** 2 for v in speeds) / len(speeds))
    if sd < MIN_SPEED_STD:
        raise ValueError('速度几乎没变（标准差 %.2f m/s）：匀速段延迟和起点分不开，要包含起步 / 刹车' % sd)
    (ux, uy), (ce, cn) = _fit_line([(e, n) for _, e, n in ts_points])
    proj = [(t, (e - ce) * ux + (n - cn) * uy) for t, e, n in ts_points]
    otab = _odometer(wheel)
    # 方向：让沿线距离和轮程同号增长
    if (proj[-1][1] - proj[0][1]) * (otab[1][-1] - otab[1][0]) < 0:
        proj = [(t, -p) for t, p in proj]
    curve = []
    best = None
    n_steps = int(round(tau_max / step))
    for k in range(n_steps + 1):
        tau = k * step
        pairs = [(s, p) for t, p in proj for s in (_interp(*otab, t - tau),) if s is not None]
        if len(pairs) < MIN_POINTS:
            continue
        n = len(pairs)
        msx = sum(s for s, _ in pairs) / n
        mpy = sum(p for _, p in pairs) / n
        sxx = sum((s - msx) ** 2 for s, _ in pairs)
        sxy = sum((s - msx) * (p - mpy) for s, p in pairs)
        scale = sxy / sxx if sxx > 0 else 1.0
        rms = math.sqrt(sum((p - mpy - scale * (s - msx)) ** 2 for s, p in pairs) / n)
        curve.append((round(tau, 4), rms))
        if best is None or rms < best[1]:
            best = (tau, rms, scale, n)
    if best is None:
        raise ValueError('全站仪点和轮速对不上时间（时间段不重叠？）')
    if best[0] >= tau_max - step / 2:
        raise ValueError('最优延迟落在搜索上限 %.2f s，数据可能有问题（时钟不同、不是直线）' % tau_max)
    return dict(latency_s=round(best[0], 4), rms_m=round(best[1], 5), scale=round(best[2], 5), points=best[3],
                speed_std=round(sd, 3), curve=curve)


# ---------------------------------------------------------------------------
# 读数据
# ---------------------------------------------------------------------------
def load_csv(ts_path, wheel_path):
    with open(ts_path, newline='') as f:
        ts = [(float(r[0]), float(r[1]), float(r[2])) for r in csv.reader(f) if r and r[0][:1] not in '#t']
    with open(wheel_path, newline='') as f:
        wh = [(float(r[0]), float(r[1])) for r in csv.reader(f) if r and r[0][:1] not in '#t']
    return ts, wh


def load_segment(path):
    """作业记录的一段（segNN 目录，mcap）→ (全站仪点, 轮速)。"""
    from mcap_ros2.reader import read_ros2_messages
    files = sorted(glob.glob(os.path.join(path, '*.mcap'))) if os.path.isdir(path) else [path]
    ts, wh = [], []
    for fn in files:
        for m in read_ros2_messages(fn, topics=['/ln160/field', '/wheel/odometry']):
            try:
                d = json.loads(m.ros_msg.data)
            except ValueError:
                continue
            if m.channel.topic == '/ln160/field':
                ts.append((float(d['t']), float(d['east']), float(d['north'])))
            elif d.get('quality') in ('speed', 'encoder') and 'speed' in d:
                wh.append((float(d['t']), float(d['speed'])))
    return ts, wh


def main(argv=None):
    ap = argparse.ArgumentParser(description='实测全站仪延迟（直线、要有起步 / 刹车）')
    ap.add_argument('segment', nargs='?', help='作业记录的 segNN 目录或 .mcap 文件')
    ap.add_argument('--csv', nargs=2, metavar=('TS_CSV', 'WHEEL_CSV'), help='自己导出的 t,east,north 和 t,speed')
    ap.add_argument('--max', type=float, default=0.5, help='最大搜索延迟 s（默认 0.5）')
    a = ap.parse_args(argv)
    if a.csv:
        ts, wh = load_csv(*a.csv)
    elif a.segment:
        ts, wh = load_segment(a.segment)
    else:
        ap.error('给一个作业记录目录，或者 --csv')
    try:
        r = estimate_latency(ts, wh, tau_max=a.max)
    except ValueError as exc:
        print('测不出来：%s' % exc)
        return 1
    print('全站仪延迟 %.3f s（沿线残差 %.1f mm，%d 个点，轮程比例 %.4f，速度标准差 %.2f m/s）'
          % (r['latency_s'], r['rms_m'] * 1000, r['points'], r['scale'], r['speed_std']))
    print('填到 user_rules.TS_LATENCY_S（现在是多少看 user_rules.py）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
