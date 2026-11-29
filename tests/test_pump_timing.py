"""水泵提前开、推迟关（user_rules.PUMP_*，2026-11-29 用户「app 加一个，就是自动，水泵延时开启和关闭，秒数按钮，比如支持
提前几秒开，和晚几秒关」）：喷线资格（painting）照图纸不变，水泵（paint.pump）提前 lead_s 秒开、推迟 lag_s 秒关；
推迟关只在正常喷完、同一段、车还在往前开时；app 发 route pump_timing，车存 pump_timing.json，马上生效。"""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from unittest import mock
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tests'), str(ROOT / 'radar_system'), str(ROOT)]
import app_link
import control_trace
import route_plan as rp
import user_rules as rules
from test_offline_reentry import Car, DT, GEO, NOZZLE, ROUTE, IdleTracker, LineMission, PathConfig, differential_config


def nozzle_car(x, y, yaw):
    return Car(*rp.axle_for((x, y), yaw, *NOZZLE) + (yaw,))


class Run:
    """开一整条 12 m 线（原地转进线、车停在 1 号点后 3 m 顺着线），每拍记 (时刻, 喷线资格, 水泵, 喷头 x, 车速, 段号)。"""

    def __init__(self, folder, lead=0., lag=0.):
        cfg = replace(differential_config(PathConfig(cruise_mps=.8)), straight_imu_enabled=False)
        self.car = car = nozzle_car(-3., 0., 0.)
        self.m = m = LineMission(car, mock.MagicMock(), IdleTracker(GEO), path_config=cfg, nozzle_x=NOZZLE,
                                 route_path=str(Path(folder) / 'route.json'), state_path=str(Path(folder) / 'line_state.json'))
        ok, msg = m.command(dict(cmd='route_pump_timing', lead_s=lead, lag_s=lag, id='p'), 0.)
        assert ok, msg
        ok, msg = m.command(dict(cmd='route_start_current', route=ROUTE.to_dict(digits=12),
                                 nozzle=dict(forward=NOZZLE[0], right=-NOZZLE[1])), 0.)
        assert ok, msg
        self.rows = []
        real = m.operations.mark_paint

        def spy(painting, pump=None):
            t = m.tracker
            self.rows.append((self.now, bool(painting), bool(pump), rp.nozzle_at(car.x, car.y, car.h, *NOZZLE)[0],
                              car.v, getattr(t, 'index', None)))
            return real(painting, pump)
        m.operations.mark_paint = spy

    def go(self, seconds=120., stop=lambda run: False):
        for i in range(int(seconds / DT)):
            self.now = i * DT
            vx, wz, _ = self.m.tick(self.now, 'NAVIGATION')
            self.car.step(vx, wz)
            if self.m.phase == 'IDLE' or stop(self):
                break
        return self

    def first(self, col):
        return next(r for r in self.rows if r[col])

    def last(self, col):
        return next(r for r in reversed(self.rows) if r[col])


class Timing(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.folder.cleanup()

    def sub(self):
        return tempfile.mkdtemp(dir=self.folder.name)

    def test_default_follows_the_drawing(self):
        self.assertEqual((rules.PUMP_LEAD_S, rules.PUMP_LAG_S, rules.PUMP_TIMING_MAX_S), (0., 0., 3.))
        r = Run(self.sub()).go()
        self.assertEqual(r.m.message, '路线完成')
        self.assertTrue(any(row[1] for row in r.rows))
        self.assertTrue(all(row[1] == row[2] for row in r.rows))

    def test_lead_opens_early_on_the_runup(self):
        base = Run(self.sub()).go()
        r = Run(self.sub(), lead=.5).go()
        on, paint = r.first(2), r.first(1)
        self.assertLess(on[0], paint[0])
        # 按此刻车速估的：助跑里在加速，实际早开 0.3–0.5 s；开泵时喷头在线头（x = 0）前、车在往前开
        self.assertTrue(.3 <= paint[0] - on[0] <= .5 + DT, paint[0] - on[0])
        self.assertTrue(-.5 < on[3] < 0., on[3])
        self.assertGreater(on[4], rules.PUMP_MIN_SPEED_MPS)
        # 喷线资格照图纸不变：起止和不提前开时一样
        self.assertAlmostEqual(paint[3], base.first(1)[3], delta=.02)
        self.assertAlmostEqual(r.last(1)[3], base.last(1)[3], delta=.02)
        # 开了就一直开到线尾（中间不断）
        i, j = r.rows.index(on), r.rows.index(r.last(1))
        self.assertTrue(all(row[2] for row in r.rows[i:j + 1]))

    def test_lag_keeps_spraying_while_still_driving_off_the_line(self):
        r = Run(self.sub(), lag=.3).go()
        end, off = r.last(1), r.last(2)
        self.assertGreater(off[0], end[0])
        self.assertLessEqual(off[0] - end[0], .3 + 1e-9)
        tail = r.rows[r.rows.index(end) + 1:r.rows.index(off) + 1]
        self.assertTrue(tail and all(row[2] and not row[1] and row[4] >= rules.PUMP_MIN_SPEED_MPS and row[5] == end[5] for row in tail))
        self.assertGreater(off[3], 12.)

    def test_long_lag_stops_when_the_car_stops(self):
        r = Run(self.sub(), lag=3.).go()
        end, off = r.last(1), r.last(2)
        self.assertLess(off[0] - end[0], 3.)           # 线尾后只有 0.4 m 开出段，车停下就关
        after = r.rows[r.rows.index(off) + 1:]
        self.assertTrue(all(not row[2] for row in after))
        self.assertTrue(all(row[4] >= rules.PUMP_MIN_SPEED_MPS for row in r.rows if row[2] and not row[1]))

    def test_protective_stop_is_not_delayed(self):
        r = Run(self.sub(), lag=1.).go(stop=lambda run: run.rows and run.rows[-1][1] and run.rows[-1][3] > 4.)
        ops, now = r.m.operations, r.now
        self.assertTrue(r.rows[-1][2])
        # 定位不可信等保护停喷：立刻关，不等推迟
        self.assertFalse(ops.pump_output(now + DT, dict(painting=False, paint_blocked='paint_position_untrusted'), 0., 1.))
        # 关过就不再因为推迟又开
        self.assertFalse(ops.pump_output(now + 2 * DT, dict(painting=False, paint_blocked='not_painting'), 0., 1.))

    def test_setting_persists_and_is_reported(self):
        folder = self.sub()
        r = Run(folder, lead=.7, lag=1.2)
        st = r.m.status()['pump_timing']
        self.assertEqual(st, dict(lead_s=.7, lag_s=1.2, max_s=3., step_s=.1))
        with open(os.path.join(folder, 'pump_timing.json'), encoding='utf-8') as fh:
            self.assertEqual((json.load(fh)['lead_s'], 1.2), (.7, 1.2))
        again = LineMission(nozzle_car(0., 0., 0.), mock.MagicMock(), IdleTracker(GEO), nozzle_x=NOZZLE,
                            state_path=os.path.join(folder, 'line_state.json'))
        self.assertEqual((again.pump_lead_s, again.pump_lag_s), (.7, 1.2))
        for bad in (dict(lead_s=-.1, lag_s=0.), dict(lead_s=0., lag_s=3.5), dict(lead_s='x', lag_s=0.), dict(lag_s=0.)):
            ok, msg = again.command(dict(cmd='route_pump_timing', id='p', **bad), 0.)
            self.assertFalse(ok, bad)
        self.assertEqual((again.pump_lead_s, again.pump_lag_s), (.7, 1.2))

    def test_trace_carries_the_pump(self):
        r = Run(self.sub(), lead=.5).go(stop=lambda run: run.rows and run.rows[-1][2] and not run.rows[-1][1])
        rec = control_trace.record(r.m, r.now, 'NAVIGATION', 0., 0.)
        self.assertIs(rec['paint']['pump'], True)
        self.assertIs(rec['paint']['painting'], False)


class WebPump(unittest.TestCase):
    """web 端水泵联锁（radar_web_server.pump_blocker，不导入 ROS，同 test_pump_reopen）按 paint.pump 判。"""
    def blocker(self, **paint):
        import threading
        from types import SimpleNamespace as NS
        from test_pump_reopen import BLOCKERS
        motion = NS(fresh=lambda: True, lock=threading.Lock(), state=dict(mode='NAVIGATION', healthy=True))
        scope = dict(bridge_node=NS(motion=motion), data_lock=threading.Lock(),
                     state=dict(line=dict(task='route', phase='RUNNING'), paint=dict(paint, _rx_monotonic=100.)),
                     time=NS(monotonic=lambda: 100.))
        exec(BLOCKERS, scope)
        return scope['pump_blocker']()

    def test_pump_flag_wins_and_old_line_node_falls_back(self):
        self.assertIsNone(self.blocker(painting=False, pump=True, paint_blocked='not_painting'))    # 提前开 / 推迟关
        self.assertEqual(self.blocker(painting=True, pump=False, paint_blocked=None), 'paint_protected')
        self.assertIsNone(self.blocker(painting=True))                                               # 旧 line_node
        self.assertEqual(self.blocker(painting=False, paint_blocked='not_painting'), 'not_painting')


class Command(unittest.TestCase):
    def parse(self, **kw):
        return app_link.parse_command(json.dumps(dict(type='route', action='pump_timing', **kw)))

    def test_parse(self):
        self.assertEqual(app_link.PUMP_TIMING_MAX_S, rules.PUMP_TIMING_MAX_S)
        out = self.parse(id='p1', lead_s=.5, lag_s=1)
        self.assertEqual((out['lead_s'], out['lag_s']), (.5, 1.))
        for bad in (dict(lead_s=.5, lag_s=1), dict(id='p', lead_s=4, lag_s=0), dict(id='p', lead_s=0, lag_s=-1),
                    dict(id='p', lead_s=True, lag_s=0)):
            with self.assertRaises(app_link.CommandError):
                self.parse(**bad)

    def test_telemetry(self):
        line = dict(pump_timing=dict(lead_s=.5, lag_s=1., max_s=3., step_s=.1))
        self.assertEqual(app_link._line_pump_timing(line['pump_timing']), dict(lead_s=.5, lag_s=1., max_s=3., step_s=.1))
        self.assertIsNone(app_link._line_pump_timing(None))


if __name__ == '__main__':
    unittest.main()
