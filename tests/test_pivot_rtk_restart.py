"""原地转完用 RTK 重新起算（2026-11-27 用户「每次原地转后自动用 RTK 重新起算」）。

原地转中万向轮打滑、卫星不可信那段推算会走偏；原来卫星回来后控制输出按 rejoin_rate_mps（4 cm/s）慢慢挪回，下一段的
助跑起步时还带着这点误差。现在任务层报原地转结束（GnssFusion.restart_after_pivot），之后 PIVOT_RESTART_WINDOW_S 内、
不在喷时的第一帧可信固定解：位置直接取它，控制输出一步对齐。车头换算（IMU → 地面）不动。"""
import math
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import gnss_fusion as gf  # noqa: E402

ANT = (.24, .2075)
BASE = .41


def config():
    # 同 Gen5（line_node.load_fusion_config）：连续输出、推算维持、卫星回来按 4 cm/s 接回
    return gf.FusionConfig(yaw_input='angle', continuous_output=True,
                           antenna_xy=ANT, baseline_yaw_body_deg=-90., dual_weight_m=.02,
                           fix_floor_m=.002, fix_sigma_scale=.25, fix_jitter_k=2.0, rtk_hold_s=9.0,
                           rejoin_rate_mps=.04, output_position_tau_s=.10)


class Rig:
    """车停在 x = 0（车头 0）；卫星、轮速、IMU 10 Hz。drift_mps：轮速谎报在走（原地转时万向轮打滑的推算误差）。"""
    def __init__(self):
        self.f = gf.GnssFusion(config())
        self.f.set_origin(31., 120.)
        self.t = 0.

    def step(self, n=1, sol='NARROW_INT', drift_mps=0., fix=True):
        for _ in range(n):
            self.t = t = round(self.t + .1, 6)
            f = self.f
            f.add_wheel(gf.WheelSample(t, drift_mps, 0.))
            f.add_imu(gf.ImuSample(t, 0., 0.))
            f.add_heading(gf.DualHeading(t, 180., 0., BASE, sol, .3, 30))
            if fix:
                self.fix(t, sol)
        return self.f.pose(self.t)

    def fix(self, t, sol='NARROW_INT'):
        f = self.f
        lat2, lon2 = f.to_geodetic(ANT[0], ANT[1] - BASE)
        f.add_fix2(gf.GnssFix(t, lat2, lon2, 0., sol, .01, .01, .02, 1., 30))
        lat, lon = f.to_geodetic(ANT[0], ANT[1])
        f.add_fix(gf.GnssFix(t, lat, lon, 0., sol, .01, .01, .02, 1., 30))

    def drifted(self):
        """好卫星 6 s，再「原地转」2 s：卫星浮点（不可信）、推算往前漂 ~10 cm。返回漂完的位姿。"""
        p = self.step(60)
        assert p.rtk_trusted, p.reasons
        assert abs(p.x) < .005, p.x
        return self.step(20, sol='FLOAT', drift_mps=.05)


def status(rig):
    return rig.f.calibration()


class PivotRtkRestart(unittest.TestCase):
    def test_output_snaps_to_rtk_on_first_trusted_fix_after_pivot(self):
        rig = Rig()
        p = rig.drifted()
        self.assertGreater(p.x, .05)                        # 推算漂出去了
        rig.f.restart_after_pivot(rig.t)
        p = rig.step(2)                                     # 卫星回来、可信
        self.assertTrue(p.rtk_trusted, p.reasons)
        self.assertLess(abs(p.x), .01)                      # 一步回到卫星
        st = status(rig)
        self.assertEqual(st['pivot_restarts'], 1)
        self.assertGreater(st['pivot_restart_m'], .05)

    def test_without_pivot_end_output_still_rejoins_slowly(self):
        rig = Rig()
        p0 = rig.drifted()
        p = rig.step(2)
        self.assertGreater(p.x, p0.x - .04 * .2 - .01)      # 原来的做法：按 4 cm/s 慢慢挪
        self.assertEqual(status(rig)['pivot_restarts'], 0)

    def test_not_while_painting(self):
        rig = Rig()
        p0 = rig.drifted()
        rig.f.set_painting(True)
        rig.f.restart_after_pivot(rig.t)
        p = rig.step(2)
        self.assertGreater(p.x, p0.x - .04 * .2 - .01)      # 在喷：照常慢慢接回，不跳
        self.assertEqual(status(rig)['pivot_restarts'], 0)

    def test_only_within_window_and_only_once(self):
        rig = Rig()
        rig.drifted()
        rig.f.restart_after_pivot(rig.t)
        rig.step(int(gf.PIVOT_RESTART_WINDOW_S * 10) + 5, sol='FLOAT')   # 窗口里一直没有可信固定解
        p0 = rig.step(1, drift_mps=.05, sol='FLOAT')
        p = rig.step(2)
        self.assertEqual(status(rig)['pivot_restarts'], 0)  # 过了窗口不再起算，照常接回
        self.assertGreater(p.x, p0.x - .04 * .2 - .01)
        rig.f.restart_after_pivot(rig.t)
        rig.step(30)
        self.assertEqual(status(rig)['pivot_restarts'], 1)  # 一次原地转只起算一次

    def test_late_fix_replay_does_not_count_twice(self):
        rig = Rig()
        rig.drifted()
        rig.f.restart_after_pivot(rig.t)
        rig.step(3, fix=False)                              # 卫星晚到：先只来轮速、IMU、测向
        t_late = rig.t
        rig.step(2)
        rig.fix(round(t_late - .1, 6))                      # 迟到的一帧插回历史，重放
        self.assertEqual(status(rig)['pivot_restarts'], 1)
        self.assertLess(abs(rig.f.pose(rig.t).x), .01)

    def test_heading_conversion_state_untouched(self):
        rig = Rig()
        rig.drifted()
        before = status(rig)['heading_filter']['bias_kind']
        yaw0 = rig.f.pose(rig.t).yaw
        rig.f.restart_after_pivot(rig.t)
        p = rig.step(2)
        self.assertEqual(status(rig)['heading_filter']['bias_kind'], before)
        self.assertLess(abs(math.degrees(gf._wrap(p.yaw - yaw0))), .2)


class MissionNotifiesPivotEnd(unittest.TestCase):
    def test_called_once_when_the_pivot_finishes(self):
        import line_mission
        calls = []
        m = types.SimpleNamespace(tracker=types.SimpleNamespace(_pivot=None), _was_pivoting=False,
                                  fusion=types.SimpleNamespace(restart_after_pivot=calls.append))
        note = line_mission.LineMission._note_pivot_end
        note(m, 1.0)
        m.tracker._pivot = 1.2
        note(m, 1.1)
        note(m, 1.2)
        self.assertEqual(calls, [])                         # 转着不报
        m.tracker._pivot = None
        note(m, 1.3)
        note(m, 1.4)
        self.assertEqual(calls, [1.3])                      # 转完那一拍报一次

    def test_fusion_without_hook_or_failing_is_ignored(self):
        import line_mission
        m = types.SimpleNamespace(tracker=types.SimpleNamespace(_pivot=None), _was_pivoting=True,
                                  fusion=object())
        line_mission.LineMission._note_pivot_end(m, 2.0)

        def boom(_t):
            raise RuntimeError('x')
        m = types.SimpleNamespace(tracker=types.SimpleNamespace(_pivot=None), _was_pivoting=True,
                                  fusion=types.SimpleNamespace(restart_after_pivot=boom))
        line_mission.LineMission._note_pivot_end(m, 2.0)


if __name__ == '__main__':
    unittest.main()
