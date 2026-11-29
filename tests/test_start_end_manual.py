"""开始作业手动选从哪头画（2026-11-29 用户「根据小车和线路的相对位置，自动或手动选择开始画线的端点」，选「开始确认框里选」）：
route start_current 带 start_end（auto / first / last），只有开放路线能选，记进任务、接入时偏离重新接入照用；
场地图纸只有一条线或一段弧（如两点虚线）时 job.start_end 同样。遥测 route_limits.start_ends 告诉 app 车端认这一项。"""
from dataclasses import replace
from pathlib import Path
import math
import sys
import tempfile
from unittest import mock
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tests'), str(ROOT / 'radar_system'), str(ROOT)]
import app_link
import field_planner as fp
import route_plan as rp
from test_offline_reentry import Car, NOZZLE, ROUTE, mission as start_mission, run

MIN_R = .556
LINE = rp.RouteSpec(kind='path', points=((0., 0.), (7., 0.), (7., 3.)), closed=False, cruise=.5)


def nozzle_car(x, y, yaw):
    return rp.axle_for((x, y), yaw, *NOZZLE) + (yaw,)


class Planner(unittest.TestCase):
    def test_first_and_last_override_the_auto_choice(self):
        car = nozzle_car(-4., 0., 0.)          # 在 1 号点后面顺着线：自动从 1 号点
        pick = lambda end: rp.start_from_nearest(LINE, car, MIN_R, nozzle_x=NOZZLE, start_end=end).points
        self.assertEqual(pick('auto')[0], (0., 0.))
        self.assertEqual(pick('first'), LINE.points)
        self.assertEqual(pick('last'), LINE.points[::-1])
        sections, _ = rp.plan_current(LINE, car, MIN_R, nozzle_x=NOZZLE, start_end='last')
        end = sections[-1].path
        self.assertLess(math.dist(rp.nozzle_at(*end.pose(end.length), *NOZZLE), (0., 0.)), rp.LINE_RUN_OUT_M + .05)

    def test_only_open_routes_have_ends(self):
        car = nozzle_car(-4., 0., 0.)
        closed = replace(LINE, points=LINE.points + ((0., 3.),), closed=True)
        circle = rp.RouteSpec(kind='circle', center=(0., 0.), radius=2.5, cruise=.5)
        for spec in (closed, circle):
            with self.subTest(kind=spec.kind, closed=spec.closed):
                self.assertEqual(rp.start_from_nearest(spec, car, MIN_R, nozzle_x=NOZZLE, start_end='auto').kind, spec.kind)
                with self.assertRaisesRegex(ValueError, '没有端点'):
                    rp.start_from_nearest(spec, car, MIN_R, nozzle_x=NOZZLE, start_end='first')
        with self.assertRaisesRegex(ValueError, '起点选择无效'):
            rp.start_from_nearest(LINE, car, MIN_R, nozzle_x=NOZZLE, start_end='middle')


class Command(unittest.TestCase):
    def parse(self, **kw):
        return app_link.parse_command(app_link.json.dumps(dict(type='route', **kw)))

    def test_start_current_carries_it(self):
        self.assertEqual(app_link.START_ENDS, rp.START_ENDS)
        for end in rp.START_ENDS:
            self.assertEqual(self.parse(action='start_current', start_end=end)['start_end'], end)
        self.assertNotIn('start_end', self.parse(action='start_current'))

    def test_rejected_elsewhere_or_unknown(self):
        with self.assertRaisesRegex(app_link.CommandError, 'start_current'):
            self.parse(action='start', start_end='last')
        with self.assertRaisesRegex(app_link.CommandError, 'auto/first/last'):
            self.parse(action='start_current', start_end='near')


class Mission(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.folder.cleanup()

    def start(self, car, folder=None, **kw):
        from test_offline_reentry import LineMission, IdleTracker, GEO, PathConfig, differential_config
        cfg = replace(differential_config(PathConfig(cruise_mps=.8)), straight_imu_enabled=False)
        m = LineMission(car, mock.MagicMock(), IdleTracker(GEO), path_config=cfg, nozzle_x=NOZZLE,
                        route_path=str(Path(folder or self.folder.name) / 'route.json'))
        return m, m.command(dict(cmd='route_start_current', route=ROUTE.to_dict(digits=12),
                                 nozzle=dict(forward=NOZZLE[0], right=-NOZZLE[1]), **kw), 0.)

    def test_last_is_planned_and_recorded(self):
        car = Car(*nozzle_car(-3., 0., 0.))      # 在 1 号点后面顺着线
        m, (ok, message) = self.start(car, start_end='last')
        self.assertTrue(ok, message)
        self.assertEqual(m.operations.record['start_end'], 'last')
        end = m.tracker.sections[-1].path
        self.assertLess(math.dist(rp.nozzle_at(*end.pose(end.length), *NOZZLE), (0., 0.)), rp.LINE_RUN_OUT_M + .05)
        self.assertEqual(m.status()['route_limits']['start_ends'], list(rp.START_ENDS))

    def test_auto_is_not_recorded_and_bad_values_refused(self):
        car = Car(*nozzle_car(-3., 0., 0.))
        m, (ok, message) = self.start(car)
        self.assertTrue(ok, message)
        self.assertNotIn('start_end', m.operations.record)
        with tempfile.TemporaryDirectory() as other:
            _, (ok, message) = self.start(Car(*nozzle_car(-3., 0., 0.)), other, start_end='middle')
        self.assertFalse(ok)
        self.assertEqual(message, '起点选择无效')

    def test_reentry_keeps_the_chosen_end(self):
        # test_offline_reentry 同一情形（给控制的航向错 58°，接入偏离后重新接入），选了从 2 号点（12, 0）开始
        car = Car(-3., 1.7, math.radians(100.), err_deg=58.)
        m, (ok, message) = self.start(car, start_end='last')
        self.assertTrue(ok, message)
        calls = []
        real = rp.plan_current

        def spy(*a, **kw):
            calls.append(kw.get('start_end'))
            return real(*a, **kw)
        with mock.patch.object(rp, 'plan_current', spy):
            messages = run(m, car, 240.)
        self.assertEqual(m.message, '路线完成', messages)
        r = m.operations.record
        self.assertGreaterEqual(r.get('reentries', 0), 1)
        self.assertEqual(r['start_end'], 'last')
        self.assertTrue(calls and set(calls) == {'last'}, calls)
        # 车最后停在 1 号点（0, 0）外
        self.assertLess(car.x, 1.)


class Field(unittest.TestCase):
    CFG = fp.Settings(forward=.24, right=.4575, body=(.911, .604, .39), radius=MIN_R)

    def job(self, start_end=None, elements=None):
        a, b = [2., 0.], [9., 0.]
        job = dict(name='两点虚线', boundary=[[-3., -5.], [14., -5.], [14., 5.], [-3., 5.]],
                   elements=elements or [dict(id='d', name='虚线', kind='polyline', closed=False, points=[a, b],
                                              dash=dict(mode='length', dash=1., gap=1., count=10))],
                   paint_speed=.5, transit_speed=1.)
        if start_end is not None:
            job['start_end'] = start_end
        return job

    def test_single_line_follows_the_choice(self):
        start = nozzle_car(-1., 0., 0.)             # 在 1 号点后面顺着线：自动从 1 号点
        auto = fp.plan(self.job(), start, self.CFG)
        self.assertEqual((auto['start_end'], auto['order'][0]['reversed']), ('auto', False))
        self.assertFalse(fp.plan(self.job('first'), start, self.CFG)['order'][0]['reversed'])
        last = fp.plan(self.job('last'), start, self.CFG)
        self.assertTrue(last['order'][0]['reversed'])
        self.assertEqual(list(last['target'][0][0]), [9., 0.])
        # 虚线仍按 1 号点量：反着画开泵的总长不变
        self.assertAlmostEqual(last['paint_length_m'], auto['paint_length_m'], places=6)

    def test_only_single_stroke_jobs_can_choose(self):
        start = nozzle_car(-1., 0., 0.)
        two = [dict(id='a', name='a', kind='polyline', closed=False, points=[[0., 0.], [5., 0.]]),
               dict(id='b', name='b', kind='polyline', closed=False, points=[[0., 2.], [5., 2.]])]
        circle = [dict(id='c', name='圆', kind='circle', center=[5., 0.], radius=2.)]
        for elements in (two, circle):
            with self.subTest(n=len(elements)):
                with self.assertRaisesRegex(ValueError, '只有一条线或一段弧'):
                    fp.plan(self.job('last', elements), start, self.CFG)
        with self.assertRaisesRegex(ValueError, '起点选择无效'):
            fp.plan(self.job('both'), start, self.CFG)

    def test_arc_that_turns_only_one_way(self):
        # 喷头在右侧、半径小于喷头侧距的弧只能往右转画：反过来那头给出明确原因，不是笼统的「无法跟踪」
        arc = [dict(id='k', name='角弧', kind='arc', center=[5., 0.], radius=.6, start_deg=180., sweep_deg=-90.)]
        start = nozzle_car(2., 0., math.pi / 2)
        ok = fp.plan(self.job('first', arc), start, self.CFG)
        self.assertFalse(ok['order'][0]['reversed'])
        with self.assertRaisesRegex(ValueError, '不能从这头画'):
            fp.plan(self.job('last', arc), start, self.CFG)


if __name__ == '__main__':
    unittest.main()
