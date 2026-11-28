"""卫星差就缓慢降到 0.5 m/s（user_rules.RTK_POOR_*，11-28 晚用户：「卫星差降速到 0.5 m，必须缓和降速」）。
PathTracker._rtk_poor_limit：正式喷直线、直线控制在用、拟合模式下这一拍没采用卫星连续 RTK_POOR_AFTER_S 就开，车速上限按
RTK_POOR_DECEL_MPS2 往 RTK_POOR_SPEED_MPS 降；卫星连续采用 RTK_POOR_RELEASE_S 才按同样斜率放回。"""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tests'), str(ROOT / 'radar_system'), str(ROOT)]
import user_rules as rules
from path_tracker import Path as Route, PathConfig, PathTracker, differential_config
from test_imu_first_straight import DT, GEO, closed_loop

# 接收机质量差（σ 4 cm、16 颗、两天线差 6 cm）的一段：拟合不采用卫星
BAD_FROM, BAD_TO = 7.5, 22.5
BAD = lambda t: (.04, 16, .06) if BAD_FROM <= t < BAD_TO else (.015, 28, .005)   # noqa: E731


def speeds(rows):
    """[(t, 车速)]：差速车照延迟后的指令走，路程差分就是实际车速。"""
    return [(b[0], (b[1] - a[1]) / DT) for a, b in zip(rows, rows[1:])]


def limiter(cruise=.8, rtk_fit=True):
    """单拍调用 _rtk_poor_limit：直线控制锁住、权重 1，guide 只留它看的字段。"""
    tr = PathTracker(Route((0., 0., 0.), [(20., 0.)]), differential_config(PathConfig(cruise_mps=cruise)), GEO)
    tr._straight_guide = NS(locked=True, rtk_accepted=True, cfg=NS(rtk_fit=rtk_fit))
    tr._straight_weight = 1.0
    tr._v_prev = cruise

    def tick(accepted, painting=True, v=cruise):
        tr._straight_guide.rtk_accepted = accepted
        out = tr._rtk_poor_limit(v, DT, painting)
        tr._v_prev = out
        return out
    return tr, tick


class ClosedLoop(unittest.TestCase):
    """0.8 m/s 的 20 m 直线，中间 15 s 接收机质量差。"""

    @classmethod
    def setUpClass(cls):
        cls.tr, cls.rows, _ = closed_loop('imu_fit', dual_bias_deg=0., quality=BAD)
        cls.v = speeds(cls.rows)

    def test_line_finishes_and_stays_straight(self):
        self.assertEqual(self.tr.st.state, 'DONE')
        self.assertLess(max(abs(e) for t, s, e in self.rows if t >= 3.), .01)

    def test_slows_to_0_5_in_the_bad_patch(self):
        self.assertGreater(min(v for t, v in self.v if 6. <= t < BAD_FROM), .79)         # 之前照常 0.8（起步 5.5 s 提到 0.8）
        slow = [v for t, v in self.v if BAD_FROM + 4. <= t < BAD_TO]                       # 0.3 s + 3 s 降完之后
        self.assertAlmostEqual(min(slow), rules.RTK_POOR_SPEED_MPS, delta=.005)
        self.assertAlmostEqual(max(slow), rules.RTK_POOR_SPEED_MPS, delta=.005)

    def test_slowing_and_speeding_up_are_gentle(self):
        # 只有急停可以急刹：降速、放回都按 RTK_POOR_DECEL_MPS2（线尾停车不算）
        v = [(t, x) for t, x in self.v if 6. <= t < self.rows[-1][0] - 4.]
        steps = [abs(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(v, v[1:])]
        self.assertLessEqual(max(steps), rules.RTK_POOR_DECEL_MPS2 + .005)

    def test_comes_back_only_after_the_release_time(self):
        # 卫星好了还要连续 RTK_POOR_RELEASE_S 才放回（不忽快忽慢）；放回去以后回到 0.8
        held = [v for t, v in self.v if BAD_TO + .5 <= t < BAD_TO + rules.RTK_POOR_RELEASE_S]
        self.assertLess(max(held), rules.RTK_POOR_SPEED_MPS + .01)
        back = [v for t, v in self.v if BAD_TO + rules.RTK_POOR_RELEASE_S + 4. <= t < self.rows[-1][0] - 4.]
        self.assertTrue(back)
        self.assertGreater(min(back), .79)


class Limiter(unittest.TestCase):
    def test_short_rejection_does_not_slow(self):
        _, tick = limiter()
        for _ in range(int(rules.RTK_POOR_AFTER_S / DT) - 1):
            self.assertEqual(tick(False), .8)
        self.assertEqual(tick(True), .8)

    def test_cruise_at_or_below_0_5_is_untouched(self):
        _, tick = limiter(cruise=.5)
        self.assertTrue(all(tick(False, v=.5) == .5 for _ in range(300)))
        _, tick = limiter(cruise=.3)
        self.assertTrue(all(tick(False, v=.3) == .3 for _ in range(300)))

    def test_only_while_painting_a_fitted_straight(self):
        _, tick = limiter()
        self.assertTrue(all(tick(False, painting=False) == .8 for _ in range(300)))   # 助跑、转场不管
        _, tick = limiter(rtk_fit=False)
        self.assertTrue(all(tick(False) == .8 for _ in range(300)))                   # rtk_trim / imu_only 下 rtk_accepted 不更新

    def test_release_needs_continuous_good_satellites(self):
        tr, tick = limiter()
        for _ in range(int(5. / DT)):
            tick(False)
        self.assertAlmostEqual(tr._rtk_poor['cap'], rules.RTK_POOR_SPEED_MPS)
        for _ in range(int(rules.RTK_POOR_RELEASE_S / DT) - 5):
            tick(True)
        tick(False)                                          # 快到 2 s 又丢一拍：重新数
        for _ in range(int(rules.RTK_POOR_RELEASE_S / DT) - 5):
            self.assertAlmostEqual(tick(True), rules.RTK_POOR_SPEED_MPS)
        for _ in range(int(10. / DT)):
            tick(True)
        self.assertIsNone(tr._rtk_poor['cap'])
        self.assertEqual(tick(True), .8)


if __name__ == '__main__':
    unittest.main()
