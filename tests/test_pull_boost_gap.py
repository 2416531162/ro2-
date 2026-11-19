"""画线往回拉加强不被偶尔一拍不可信打掉（2026-11-19 用户「先修 PullBoost」）。

10-11 草地 224010：卫星约 2% 的拍子不可信，旧 PullBoost 一拍不可信就清零重新累计 1 m，
推算横偏 >1 cm 的时间占 34%，加强只开了 8%。"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
from line_cascade import ImuFirstConfig, PullBoost

STEP = .01   # 每拍走 1 cm


def run(boost, n, e=.02, good=True):
    on = False
    for _ in range(n):
        on = boost.update(e, good, STEP)
    return on


class PullBoostGap(unittest.TestCase):
    def setUp(self):
        self.cfg = ImuFirstConfig(rtk_trim=False, rtk_fit=True)
        self.boost = PullBoost(self.cfg)

    def test_one_untrusted_tick_every_50_does_not_stop_boost(self):
        on_ticks = 0
        for i in range(500):
            on_ticks += self.boost.update(.02, i % 50 != 49, STEP)
        self.assertTrue(self.boost.on)
        # 1 m 后打开，之后一直开着（旧逻辑每 0.5 m 被清零，永远到不了 1 m）
        self.assertGreater(on_ticks, 380)

    def test_single_untrusted_tick_keeps_boost_on(self):
        self.assertTrue(run(self.boost, 110))
        self.assertTrue(self.boost.update(.02, False, STEP))
        self.assertTrue(self.boost.update(.02, True, STEP))

    def test_untrusted_ticks_do_not_count_toward_persist(self):
        run(self.boost, 50)
        run(self.boost, 25, good=False)          # 0.25 m 不可信：不清零也不累计
        self.assertFalse(run(self.boost, 49))
        self.assertTrue(run(self.boost, 1))

    def test_long_untrusted_stretch_resets(self):
        self.assertTrue(run(self.boost, 110))
        self.assertFalse(run(self.boost, 30, good=False))   # 连续 0.3 m 不可信
        self.assertFalse(run(self.boost, 50))               # 重新累计

    def test_nonfinite_error_counts_as_untrusted(self):
        self.assertTrue(run(self.boost, 110))
        self.assertTrue(self.boost.update(float('nan'), True, STEP))
        self.assertTrue(self.boost.update(None, True, STEP))
        self.assertFalse(run(self.boost, 30, e=None))

    def test_return_inside_release_still_turns_off(self):
        self.assertTrue(run(self.boost, 110))
        self.assertFalse(self.boost.update(.004, True, STEP))

    def test_side_change_restarts(self):
        self.assertTrue(run(self.boost, 110))
        self.assertFalse(run(self.boost, 99, e=-.02))
        self.assertTrue(run(self.boost, 1, e=-.02))


if __name__ == '__main__':
    unittest.main()
