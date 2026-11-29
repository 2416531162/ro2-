"""差速车弯道曲率前馈往前看（user_rules.FF_PREVIEW_S，11-29）：实车下发角速度到车真转出来约 0.2 s（纯延迟 0.04 s + 时间常数
0.15 s，rtk- tools5/turn_delay.py），控制器按 delay_s 0.30 + lead_s 0.03 + 0.05 一共 0.38 s 往前看，弧变直线时早回轮，出弯往弯外偏。"""
from collections import deque
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import math
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import user_rules as rules
from path_tracker import Path as Route, PathConfig, PathTracker, differential_config
from robot_core.kinematics import ChassisGeometry

DT = .01
GEO = ChassisGeometry(drive='differential', track_m=.675, diff_min_radius_m=.5)


def exit_error(cfg, kappa=1 / 1.5, speed=.5, pure=.04, tau=.15):
    """在 R 1.5 m 的弧上走稳了出弯接直线：出弯后 2 m 内后轴对路线的最大横偏（m）。底盘按实测：纯延迟 + 一阶。"""
    tr = PathTracker(Route((0., 0., 0.), [(4., kappa), (3., 0.)]), cfg, GEO)
    x = y = yaw = 0.
    v, w = speed, speed * kappa
    sent = deque([(0., speed, speed * kappa)] * int(round(pure / DT)))
    pose = lambda: NS(x=x, y=y, yaw=yaw, speed=v, yaw_rate=w, usable_for_control=True, quality='RTK_FIXED', reasons=(),
                      correction_xy=(0., 0.), correction_yaw=0., rtk_trusted=True, hold_age_s=0.)
    assert tr.start(pose())
    worst, t = 0., 0.
    while t < 30. and tr.st.state == 'RUNNING':
        vc, wc = tr.update(pose(), DT)
        sent.append((t, vc, wc))
        _, vt, wt = sent.popleft()
        v += (vt - v) * DT / (tau + DT)
        w += (wt - w) * DT / (tau + DT)
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
        t += DT
        if 4. <= tr.st.s <= 6.:
            worst = max(worst, abs(tr.st.e))
        if tr.st.s > 6.:
            break
    return worst


class ArcExitPreview(unittest.TestCase):
    def test_rule(self):
        self.assertAlmostEqual(rules.FF_PREVIEW_S, -.05)
        self.assertAlmostEqual(differential_config(PathConfig()).ff_preview_s, rules.FF_PREVIEW_S)

    def test_arc_exit_swings_out_less_than_with_the_old_preview(self):
        new = differential_config(PathConfig(cruise_mps=.5, arc_speed_mps=None))
        old = replace(new, ff_preview_s=.05)
        e_new, e_old = exit_error(new), exit_error(old)
        self.assertLess(e_new, e_old)
        self.assertLess(e_new, .006, (e_new, e_old))


if __name__ == '__main__':
    unittest.main()
