"""直线推算不按走向滞后平移（user_rules.TRACK_LAG_IN_FIT，2026-11-29 用户「直线拟合里不补走向滞后」）：
ImuFirstGuide 的卫星轨迹拟合（IMU 推算）和位置跟随不再按「车头 + 滞后角」平移；目标车头超前照旧用滞后角。"""
from dataclasses import replace
from pathlib import Path
import math
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import line_cascade as lc
import user_rules as rules
from path_tracker import PathConfig, differential_config

DEG = math.pi / 180
NOZZLE = (.235, -.465)


def cfg(**kw):
    c = differential_config(PathConfig()).straight_imu_first
    return replace(c, **kw) if kw else c


def drive(c, lag_deg, metres=6.0, step=.02):
    """顺着线直开 metres（车头正对线、卫星横偏一直 0），跟踪器每拍给滞后角 lag_deg：返回 (拟合 IMU 推算横移, 推算横偏)。"""
    g = lc.ImuFirstGuide(c)
    g.offset, g.offset_n, g.locked = 0.0, 50, True
    g.runup_fit = True
    for _ in range(int(metres / step)):
        g.track_lag_in = lag_deg * DEG
        g.update(0.0, 0.0, step, step / .5, NOZZLE, True, steering=True, raw=True)
    return g._fit['imu'], g.e, g


class TrackLagInFit(unittest.TestCase):
    def test_rule_default_off(self):
        self.assertIs(rules.TRACK_LAG_IN_FIT, False)
        self.assertIs(cfg().track_lag_in_fit, False)
        self.assertGreater(cfg().track_lag_m, 0.0)            # 滞后模型本身照旧（融合、超前还用）

    def test_dead_reckoning_ignores_the_lag(self):
        imu0, e0, _ = drive(cfg(), 0.0)
        imu1, e1, g = drive(cfg(), 0.5)
        self.assertAlmostEqual(imu1, imu0, places=9)           # 推算不按滞后角平移
        self.assertAlmostEqual(e1, e0, places=6)
        self.assertAlmostEqual(math.degrees(g.track_lag), 0.5, places=9)   # 超前用的滞后角还在
        self.assertEqual(g._dr_lag, 0.0)

    def test_old_behaviour_still_available(self):
        imu0, _, _ = drive(cfg(track_lag_in_fit=True), 0.0)
        imu1, _, g = drive(cfg(track_lag_in_fit=True), 0.5)
        # 6 m × sin(0.5°) ≈ 5.2 cm：原来推算按滞后角平移
        self.assertAlmostEqual(imu1 - imu0, 6.0 * math.sin(0.5 * DEG), delta=.002)
        self.assertAlmostEqual(g._dr_lag, 0.5 * DEG, places=9)

    def test_lead_still_uses_the_lag(self):
        c = cfg()
        targets = []
        for lag in (0.0, 0.3):
            _, _, g = drive(c, lag, metres=1.0)
            g.e = 0.02                                          # 线左 2 cm，往回拉
            t = 0.0
            for _ in range(1000):                               # 目标车头有限速，走够了看收敛到哪
                t, *_ = lc.imu_first_target(c, g, t, 0.0, .02, 30.0, 1.0, True)
            targets.append(t)
        self.assertNotAlmostEqual(targets[0], targets[1], places=6)

    def test_flag_must_be_bool(self):
        with self.assertRaises(ValueError):
            cfg(track_lag_in_fit=1)


if __name__ == '__main__':
    unittest.main()
