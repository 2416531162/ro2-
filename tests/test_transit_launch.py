"""不喷的前进接入 / 转场起步（user_rules.TRANSIT_LAUNCH_ALIGN，11-29 用户「赶路为啥没升到1.5m速度，车一顿一顿的走」）：
起步稳定段原来要喷头贴线 2 cm、车头 1.5° 才放开提速，交接那 1 s 里一不稳又收回 0.45。接入线上偏几厘米没关系，
收稳一次就放、不收回；线头前助跑照旧。"""
from collections import deque
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import user_rules as rules
from path_tracker import Path as Route, PathConfig, Section, SectionTracker, differential_config
from robot_core.kinematics import ChassisGeometry

GEO = ChassisGeometry(drive='differential', track_m=.675, diff_min_radius_m=.5)
DT = .02


def drive(transit_m=20., y0=0., bump_every_s=None, paint_from=1.5, line_m=6.):
    """沿 x 轴：前进转场 transit_m（1.5 m/s）接前进喷线段（助跑 paint_from 后开喷）。理想差速车（执行延迟 0.3 s），
    起步离接入线横向 y0；bump_every_s：每隔这么久有 0.1 s 车身角速度和下发对不上 6°/s（草地一颠）。
    返回转场段里 [(x, 跟踪器车速目标)]。"""
    a = Section(1, Route((0., 0., 0.), [(transit_m, 0.)]))
    a.field_role, a.cruise_mps, a.paint_from_m = 'transit', 1.5, transit_m
    b = Section(1, Route((transit_m, 0., 0.), [(paint_from + line_m, 0.)]))
    b.field_role, b.cruise_mps, b.paint_from_m = 'paint', .8, paint_from
    tr = SectionTracker([a, b], differential_config(PathConfig(cruise_mps=.8)), GEO)
    x = v = w = t = yaw = 0.
    y = y0
    sent = deque([(0., 0., 0.)])
    rows = []

    def pose():
        bump = bump_every_s is not None and t > 1. and (t % bump_every_s) < .1
        return NS(x=x, y=y, yaw=yaw, speed=v, yaw_rate=w + (math.radians(6.) if bump else 0.), usable_for_control=True,
                  quality='RTK_FIXED', reasons=(), correction_xy=(0., 0.), correction_yaw=0., rtk_trusted=True, hold_age_s=0.)
    assert tr.start(pose())
    while t < 60. and tr.st.state == 'RUNNING' and x < transit_m - .2:
        vc, wc = tr.update(pose(), DT)
        sent.append((t, vc, wc))
        while len(sent) > 1 and sent[1][0] <= t - .3:
            sent.popleft()
        _, v, w = sent[0]
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
        rows.append((x, tr.st.v_cmd if tr.st.v_cmd is not None else vc))
    return rows


def drops(rows, until_x):
    """跟踪器车速目标从走过的最高往下掉的最大一下（m/s），只看 until_x 之前（之后是进线前按刹车曲线减速）。"""
    top, worst = 0., 0.
    for x, v in rows:
        if x > until_x:
            break
        top = max(top, v)
        worst = max(worst, top - v)
    return worst


class TransitLaunch(unittest.TestCase):
    def test_rule(self):
        self.assertFalse(rules.TRANSIT_LAUNCH_ALIGN)

    def test_offset_transit_speeds_up_without_waiting_to_be_on_the_line(self):
        """离接入线 10 cm 起步：原来要先拉回 2 cm 以内才放开提速（理想车也要走 1.6 m 多；实车草地上、仿真 130103 那条
        一直偏 3–9 cm，整段 0.45）；现在收稳就放，1 m 内就过 0.6，照样提到 1.5。"""
        first = lambda rows: next(x for x, v in rows if v > .6)
        new = drive(y0=.10)
        with mock.patch.object(rules, 'TRANSIT_LAUNCH_ALIGN', True):
            old = drive(y0=.10)
        self.assertGreater(first(old), 1.4)
        self.assertLess(first(new), 1.0, (first(new), first(old)))
        self.assertGreater(max(v for _, v in new), 1.4)

    def test_bumps_do_not_pull_speed_back_to_settle_speed(self):
        """草地一颠（车身角速度和下发对不上）：原来交接中收回 0.45、一顿一顿；现在放开以后不往下掉。"""
        new = drops(drive(bump_every_s=.8), 12.)
        with mock.patch.object(rules, 'TRANSIT_LAUNCH_ALIGN', True):
            old = drops(drive(bump_every_s=.8), 12.)
        self.assertGreater(old, .1)
        self.assertLess(new, .02, (new, old))

    def test_aligned_transit_unchanged(self):
        """贴着接入线、没有颠簸：和原来一样。"""
        new = drive()
        with mock.patch.object(rules, 'TRANSIT_LAUNCH_ALIGN', True):
            old = drive()
        self.assertAlmostEqual(max(v for _, v in new), max(v for _, v in old), places=3)


if __name__ == '__main__':
    unittest.main()
