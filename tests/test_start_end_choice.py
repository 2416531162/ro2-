"""开始作业从开放路线哪一头画（2026-11-29 用户「根据小车和线路的相对位置，自动选择开始画线的端点」，选「按接入用时」）：
两头各按真要走的进线估时，挑省时的，一样快挑离喷头近的。改 10-01「从离车近的那一头开始」。"""
from dataclasses import replace
from pathlib import Path
import math
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import route_plan as rp

NOZZLE = (.24, -.4575)
MIN_R = .556
LINE = rp.RouteSpec(kind='path', points=((0., 0.), (7., 0.)), closed=False, cruise=.5)
E, W = 0., math.pi


def car(x, y, yaw):
    """喷头在 (x, y)、车头朝 yaw 时的后轴位姿。"""
    return rp.axle_for((x, y), yaw, *NOZZLE) + (yaw,)


def first_point(spec, pose):
    return rp.start_from_nearest(spec, pose, MIN_R, nozzle_x=NOZZLE).points[0]


class StartEndChoice(unittest.TestCase):
    def test_behind_a_line_head_facing_along_starts_there(self):
        for turn in ('arc', 'pivot'):
            with self.subTest(turn=turn):
                spec = replace(LINE, entry_turn=turn)
                self.assertEqual(first_point(spec, car(-4., 0., E)), (0., 0.))
                self.assertEqual(first_point(spec, car(11., 0., W)), (7., 0.))
                info = {}
                rp.plan_current(spec, car(-4., 0., E), MIN_R, nozzle_x=NOZZLE, info=info)
                self.assertEqual(info['entry_turn'], 'straight')

    def test_heading_decides_when_the_ends_are_about_as_near(self):
        # 喷头在线中间偏 1 号点 10 cm：以前从近的 1 号点开始（掉两次头），现在顺着车头去 2 号点掉一次头反着画
        for turn in ('arc', 'pivot'):
            with self.subTest(turn=turn):
                spec = replace(LINE, entry_turn=turn)
                self.assertEqual(first_point(spec, car(3.4, 0., E)), (7., 0.))
                self.assertEqual(first_point(spec, car(3.6, 0., W)), (0., 0.))
                self.assertEqual(first_point(spec, car(3.4, 1., E)), (7., 0.))
                sections, _ = rp.plan_current(spec, car(3.4, 0., E), MIN_R, nozzle_x=NOZZLE)
                last = sections[-1].path
                # 反着画：最后停在 1 号点外（喷头开出线尾）
                self.assertLess(rp.nozzle_at(*last.pose(last.length), *NOZZLE)[0], 0.)

    def test_each_end_is_costed_with_the_real_entry(self):
        for pose in (car(-4., 0., E), car(3.4, 1., E), car(8., 0., W), car(4., -5., math.pi / 2)):
            with self.subTest(pose=pose):
                costs = []
                for order in (LINE.points, LINE.points[::-1]):
                    run = replace(LINE, points=order)
                    first = rp._pivot_route_sections(run, MIN_R, NOZZLE)[0][0]
                    bare = (1, first[1], [])
                    secs = rp._entry(bare, pose, NOZZLE, rp._entry_fn(bare, pose, NOZZLE), run.entry_turn,
                                     run.turn_radius, run.entry_runup_m)[0]
                    costs.append(rp.entry_seconds(secs, pose[2]))
                want = LINE.points[0] if costs[0] <= costs[1] else LINE.points[-1]
                self.assertEqual(first_point(LINE, pose), want)

    def test_open_waypoint_polyline_and_ackermann_also_pick_by_entry(self):
        pts = rp.RouteSpec(kind='points', points=((0., 0.), (7., 0.), (7., 5.)), closed=False, cruise=.5)
        self.assertEqual(rp.start_from_nearest(pts, car(7., 9., -math.pi / 2), MIN_R, nozzle_x=NOZZLE).points[0], (7., 5.))
        # 阿克曼车（不给 nozzle_x）按 Dubins 接入路程估：车在 2 号点外朝着线，从 2 号点开始
        self.assertEqual(rp.start_from_nearest(LINE, (9., 0., W), MIN_R).points[0], (7., 0.))
        self.assertEqual(rp.start_from_nearest(LINE, (-2., 0., E), MIN_R).points[0], (0., 0.))


if __name__ == '__main__':
    unittest.main()
