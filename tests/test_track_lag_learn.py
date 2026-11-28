"""滞后强度每条线在线学（user_rules.TRACK_LAG_LEARN / TRACK_LAG_GAIN_*，11-28 深夜用户「做一个实时学习」，每条线自己学）。
推算用的滞后角 = g × 模型滞后角（TrackLag，1.5 m / TRACK_LAG_MAX_DEG）；g 由单独的小卡尔曼按拟合采用的卫星点学，先验 1，
主拟合不动，学准了才慢慢用上（用上之前和固定模型一模一样）。
开环：车头按助跑那样 ±2° 来回摆，真走向 = 车头 + g_真 × 模型滞后角，卫星 1 mm 噪声；看学到的 g 和推算准不准。"""
from dataclasses import replace
import math
from pathlib import Path
import random
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import user_rules as rules
from line_cascade import ImuFirstConfig, ImuFirstGuide, TrackLag
from path_tracker import PathConfig, differential_config

DEG = math.pi / 180.0
DT = .02
CFG = differential_config(PathConfig()).straight_imu_first


def swing_line(g_true, learn=True, amp_deg=2.0, period_m=6.0, metres=14.0, v=.5, noise_m=.001, seed=1, poor_sky=False,
               **cfg_kw):
    """返回 (guide, [(路程, 真横偏, 推算横偏)])。poor_sky：一开始就在楼下模式；cfg_kw 改 ImuFirstConfig。"""
    cfg = replace(CFG, track_lag_learn=learn, **cfg_kw)
    g = ImuFirstGuide(cfg)
    g.offset, g.offset_n, g.locked = 0.0, 50, True
    g.poor_sky = poor_sky
    lag, rng = TrackLag(), random.Random(seed)
    rel = lambda s: amp_deg * DEG * math.sin(2 * math.pi * s / period_m)   # noqa: E731
    s = e = 0.0
    g.track_lag_in = lag.step(cfg, rel(0.0), v, DT)
    g.update(e, rel(0.0), 0.0, DT, (0.0, 0.0), True)
    out = []
    while s < metres:
        d = v * DT
        r0 = rel(s)
        s += d
        r1 = rel(s)
        g.track_lag_in = lag.step(cfg, r1, v, DT)
        e += d * math.sin(0.5 * (r0 + r1) + g_true * g.track_lag_in)
        out.append((s, e, g.update(e + rng.gauss(0.0, noise_m), r1, d, DT, (0.0, 0.0), True)))
    return g, out


def tail_error(out, metres=6.0):
    end = out[-1][0]
    return max(abs(est - e) for s, e, est in out if s > end - metres)


class Defaults(unittest.TestCase):
    def test_gen5_learns_from_a_prior_of_the_fixed_model(self):
        self.assertTrue(rules.TRACK_LAG_LEARN)
        self.assertTrue(CFG.rtk_fit and CFG.track_lag_learn)
        g = ImuFirstGuide(CFG)
        self.assertEqual(g.track_lag_gain, 1.0)

    def test_config_validation(self):
        for kw in (dict(track_lag_learn=1), dict(track_lag_gain_sigma=0.0), dict(track_lag_gain_use_sigma=-1.0),
                   dict(track_lag_gain_rate_m=float('nan')), dict(track_lag_gain_max=0.5)):
            with self.subTest(**kw), self.assertRaises(ValueError):
                replace(ImuFirstConfig(), **kw)


class Learn(unittest.TestCase):
    def test_learns_the_strength_of_the_ground_lag(self):
        for g_true in (0.0, 0.5, 1.0, 2.0):
            with self.subTest(g_true=g_true):
                g, out = swing_line(g_true)
                st = g.status()
                self.assertAlmostEqual(st['first_track_lag_gain_fit'], g_true, delta=.15)
                self.assertLess(st['first_track_lag_gain_sigma'], rules.TRACK_LAG_GAIN_USE_SIGMA)
                self.assertAlmostEqual(g.track_lag_gain, g_true, delta=.15)          # 学准了就用上
                self.assertLess(tail_error(out), .0025)

    def test_estimate_is_better_than_the_fixed_model_when_the_ground_differs(self):
        for g_true in (0.0, 2.0):
            with self.subTest(g_true=g_true):
                _, on = swing_line(g_true)
                _, off = swing_line(g_true, learn=False)
                self.assertGreater(tail_error(off), .003)
                self.assertLess(tail_error(on), .6 * tail_error(off))

    def test_same_as_the_fixed_model_when_the_ground_matches_it(self):
        _, on = swing_line(1.0)
        _, off = swing_line(1.0, learn=False)
        self.assertLess(abs(tail_error(on) - tail_error(off)), .0005)

    def test_without_heading_swing_nothing_is_learned_and_the_prior_is_kept(self):
        # 直线上车头不动：模型滞后角一直 0，学不到东西，g 留在 1、不确定度不变，推算和不学一模一样
        for g_true in (0.0, 2.0):
            with self.subTest(g_true=g_true):
                g, on = swing_line(g_true, amp_deg=0.0)
                _, off = swing_line(g_true, amp_deg=0.0, learn=False)
                st = g.status()
                self.assertEqual(g.track_lag_gain, 1.0)
                self.assertAlmostEqual(st['first_track_lag_gain_fit'], 1.0, places=9)
                self.assertAlmostEqual(st['first_track_lag_gain_sigma'], rules.TRACK_LAG_GAIN_SIGMA, places=9)
                self.assertEqual([round(x[2], 12) for x in on], [round(x[2], 12) for x in off])

    def test_nothing_is_learned_in_poor_sky_mode(self):
        # 楼下模式（卫星差、多路径）不学也不挪：11-24 那种每根天线 1.2 cm、4 m 的慢偏会被学成滞后
        stay = dict(poor_sky_exit_e_m=1.0, poor_sky_exit_raw_e_m=1.0, poor_sky_exit_deg=30.0)   # 这趟不出楼下模式
        g, on = swing_line(0.0, poor_sky=True, **stay)
        _, off = swing_line(0.0, poor_sky=True, learn=False, **stay)
        self.assertTrue(g.poor_sky)
        st = g.status()
        self.assertEqual(g.track_lag_gain, 1.0)
        self.assertEqual(st['first_track_lag_gain_fit'], 1.0)
        self.assertEqual([round(x[2], 12) for x in on], [round(x[2], 12) for x in off])

    def test_used_gain_moves_slowly_and_stays_in_range(self):
        cfg = CFG
        gains, prev = [], 1.0
        g2 = ImuFirstGuide(replace(cfg))
        g2.offset, g2.offset_n, g2.locked = 0.0, 50, True
        lag, rng = TrackLag(), random.Random(1)
        s = e = 0.0
        rel = lambda s: 2 * DEG * math.sin(2 * math.pi * s / 6.0)   # noqa: E731
        g2.track_lag_in = lag.step(cfg, rel(0.0), .5, DT)
        g2.update(0.0, 0.0, 0.0, DT, (0.0, 0.0), True)
        while s < 14.0:
            d = .5 * DT
            r0 = rel(s)
            s += d
            g2.track_lag_in = lag.step(cfg, rel(s), .5, DT)
            e += d * math.sin(0.5 * (r0 + rel(s)))
            g2.update(e + rng.gauss(0.0, .001), rel(s), d, DT, (0.0, 0.0), True)
            self.assertLessEqual(abs(g2.track_lag_gain - prev), rules.TRACK_LAG_GAIN_RATE_M * d + 1e-12)
            self.assertTrue(0.0 <= g2.track_lag_gain <= rules.TRACK_LAG_GAIN_MAX)
            gains.append(g2.track_lag_gain)
            prev = g2.track_lag_gain
        self.assertEqual(gains[0], 1.0)                      # 一开始没把握，照旧 1
        self.assertLess(gains[-1], .2)

    def test_each_line_learns_on_its_own(self):
        g, _ = swing_line(0.0)
        self.assertLess(g.track_lag_gain, .2)
        g.reset()
        self.assertEqual(g.track_lag_gain, 1.0)
        g.offset, g.offset_n, g.locked = 0.0, 50, True
        g.track_lag_in = 0.0
        g.update(0.0, 0.0, 0.0, DT, (0.0, 0.0), True)
        self.assertEqual(g.status()['first_track_lag_gain_fit'], 1.0)

    def test_estimate_uses_the_learned_gain(self):
        g, _ = swing_line(0.0)
        g.track_lag_in = .4 * DEG
        g.update(g.e, 0.0, .01, DT, (0.0, 0.0), True)
        self.assertAlmostEqual(g.track_lag, g.track_lag_gain * .4 * DEG, places=12)

    def test_learning_off_uses_the_model_as_is(self):
        g, _ = swing_line(0.0, learn=False)
        self.assertEqual(g.track_lag_gain, 1.0)
        self.assertIsNone(g.status()['first_track_lag_gain_fit'])
        self.assertAlmostEqual(g.track_lag, g.track_lag_in, places=15)


if __name__ == '__main__':
    unittest.main()
