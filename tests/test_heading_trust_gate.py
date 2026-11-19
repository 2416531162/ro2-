"""IMU 为主、测向可信才纠（2026-11-19 用户：「IMU 权重加大，卫星只在可信的时候纠偏」）。

11-19 早上 03:57 那趟 IMU 直行：测向用星 15–19 颗（σ 报 1.0–1.6°）时连着偏 4° 好几秒，用星 20–21 颗也偏过 2 s，
IMU（SCH16T-K01）和 RTK 轨迹方向一直对得上。旧融合直行按 2 s 时间常数跟测向、差得多时一帧就快校，融合航向被拉偏 4.5°。
这里车直走（车头 0），IMU 不转，双天线测向说偏了 4°，看融合航向跟不跟。"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import gnss_fusion as gf

ANT = (.24, .2075)
BASE = .41


class Rig:
    def __init__(self, gate=True):
        extra = dict(heading_trust_gate=True) if gate else {}
        self.f = gf.GnssFusion(gf.FusionConfig(drive_differential=True, yaw_input='angle', continuous_output=True,
                                               antenna_xy=ANT, baseline_yaw_body_deg=-90., **extra))
        self.f.set_origin(31., 120.)
        self.t, self.x = 0., 0.

    def step(self, n=1, speed=.8, off_deg=0., sats=30, sigma=.3, imu=True):
        """off_deg：测向比真实车头偏多少（左转为正）；sats / sigma：测向用星、测向 σ。"""
        for _ in range(n):
            self.t = round(self.t + .1, 6)
            self.x += speed * .1
            t, f = self.t, self.f
            f.add_wheel(gf.WheelSample(t, speed, 0.))
            if imu:
                f.add_imu(gf.ImuSample(t, 0., 0.))
            f.add_heading(gf.DualHeading(t, 180. - off_deg, 0., BASE, 'NARROW_INT', sigma, sats))
            lat, lon = f.to_geodetic(self.x + ANT[0], ANT[1])
            f.add_fix(gf.GnssFix(t, lat, lon, 0., 'NARROW_INT', .01, .01, .02, 1., 30))
            lat2, lon2 = f.to_geodetic(self.x + ANT[0], ANT[1] - BASE)
            f.add_fix2(gf.GnssFix(t, lat2, lon2, 0., 'NARROW_INT', .01, .01, .02, 1., 30))
        return f.pose(self.t)

    def ready(self):
        p = self.step(n=50)
        assert p is not None and p.rtk_trusted, p
        assert abs(math.degrees(p.yaw)) < .05, math.degrees(p.yaw)
        return self


def yaw_deg(pose):
    return math.degrees(pose.yaw)


class HeadingTrustGate(unittest.TestCase):
    def test_low_sats_heading_does_not_pull_imu(self):
        rig = Rig().ready()
        p = rig.step(n=60, off_deg=4., sats=16, sigma=1.4)
        self.assertLess(abs(yaw_deg(p)), .05)
        self.assertEqual(rig.f.calibration()['heading_filter']['untrusted_skipped'], 60)

    def test_old_config_followed_low_sats_heading(self):
        # 不启用时（旧车 / 改之前）：同样的测向 6 s 内把航向拉过去 3° 以上
        rig = Rig(gate=False).ready()
        p = rig.step(n=60, off_deg=4., sats=16, sigma=1.4)
        self.assertGreater(abs(yaw_deg(p)), 3.)

    def test_17_to_19_sats_need_small_sigma(self):
        for sigma, moves in ((.8, True), (1.4, False)):
            with self.subTest(sigma=sigma):
                rig = Rig().ready()
                p = rig.step(n=60, off_deg=4., sats=18, sigma=sigma)
                if moves:
                    self.assertGreater(abs(yaw_deg(p)), .5)
                else:
                    self.assertLess(abs(yaw_deg(p)), .05)

    def test_trusted_short_jump_is_not_snapped_to(self):
        # 用星 21 颗的测向偏 4° 1 s：直行按 2 s 慢校，不一帧快校跟过去
        rig = Rig().ready()
        p = rig.step(n=10, off_deg=4., sats=21, sigma=1.2)
        self.assertLess(abs(yaw_deg(p)), 2.)

    def test_trusted_steady_offset_is_followed(self):
        # 可信测向一直稳定差 4°（真是推算错了）：按直行 2 s 时间常数跟，8 s 内跟上
        rig = Rig().ready()
        p = rig.step(n=80, off_deg=4., sats=25, sigma=.3)
        self.assertGreater(yaw_deg(p), 3.8)

    def test_imu_down_still_uses_heading(self):
        # IMU 断了：测向不够可信也照用（不能没有航向）
        rig = Rig().ready()
        p = rig.step(n=30, off_deg=4., sats=16, sigma=1.4, imu=False)
        self.assertGreater(yaw_deg(p), 3.)


if __name__ == '__main__':
    unittest.main()
