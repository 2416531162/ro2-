"""走向滞后上限手动改、app 地图状态栏显示（user_rules.TRACK_LAG_MANUAL_*，11-28 深夜用户「固定 0.5，app 地图状态栏显示
实时的滞后，更多支持自己手动修改」）。app 发 route track_lag（max_deg），车存 track_lag.json；没作业马上生效（融合、直线推算、
超前三处一起），作业中改的等这次作业结束；遥测 line.track_lag。"""
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tests'), str(ROOT / 'radar_system'), str(ROOT)]
import app_link
import user_rules as rules
import test_single_antenna as T


def mission(tmp):
    dual, single = T.gen5_configs()
    return T.LineMission(T.gf.GnssFusion(dual), T.gf, single_config=single, state_path=os.path.join(tmp, 'line_state.json'))


def set_lag(m, value, cid='t1'):
    return m.command(dict(cmd='route_track_lag', max_deg=value, id=cid), 0.0)


def in_use(m):
    """(直线 IMU 配置的上限, 融合配置的上限, 双天线 / 单天线配置的上限)。"""
    return (m.path_cfg.straight_imu_first.track_lag_max_deg, m.fusion.config.track_lag_max_deg,
            tuple(c.track_lag_max_deg for c in m._antenna_configs.values() if c is not None))


class Rules(unittest.TestCase):
    def test_fixed_0_5_and_manual_range(self):
        self.assertEqual(rules.TRACK_LAG_MAX_DEG, 0.5)
        self.assertEqual((rules.TRACK_LAG_MANUAL_MIN_DEG, rules.TRACK_LAG_MANUAL_MAX_DEG), (0.1, 1.0))
        self.assertEqual(app_link.TRACK_LAG_LIMITS_DEG, (rules.TRACK_LAG_MANUAL_MIN_DEG, rules.TRACK_LAG_MANUAL_MAX_DEG))


class Mission(unittest.TestCase):
    def test_default_is_the_rule(self):
        with tempfile.TemporaryDirectory() as tmp:
            m = mission(tmp)
            self.assertEqual(in_use(m), (0.5, 0.5, (0.5, 0.5)))
            st = m.status()['track_lag']
            self.assertEqual((st['max_deg'], st['saved_max_deg'], st['min_deg'], st['max_allowed_deg']), (0.5, 0.5, 0.1, 1.0))

    def test_idle_change_takes_effect_everywhere_and_survives_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            m = mission(tmp)
            ok, msg = set_lag(m, 0.7)
            self.assertTrue(ok, msg)
            self.assertIn('已生效', msg)
            self.assertEqual(in_use(m), (0.7, 0.7, (0.7, 0.7)))      # 直线推算 / 超前和融合一起
            self.assertEqual(m.status()['track_lag']['max_deg'], 0.7)
            with open(os.path.join(tmp, 'track_lag.json'), encoding='utf-8') as fh:
                self.assertEqual(json.load(fh)['max_deg'], 0.7)
            m2 = mission(tmp)                                          # 重启：照旧用存着的
            self.assertEqual(in_use(m2), (0.7, 0.7, (0.7, 0.7)))

    def test_change_during_a_job_waits_until_it_ends(self):
        with tempfile.TemporaryDirectory() as tmp:
            m = mission(tmp)
            m.phase = 'RUNNING'
            ok, msg = set_lag(m, 0.3)
            self.assertTrue(ok, msg)
            self.assertIn('作业结束后生效', msg)
            self.assertEqual(in_use(m), (0.5, 0.5, (0.5, 0.5)))
            st = m.status()['track_lag']
            self.assertEqual((st['max_deg'], st['saved_max_deg']), (0.5, 0.3))
            m.phase = 'IDLE'
            with mock.patch.object(type(m.operations), 'held', new_callable=mock.PropertyMock, return_value=True):
                m._apply_track_lag()                                   # 暂停着的作业也算没结束
                self.assertEqual(in_use(m)[0], 0.5)
            m._apply_track_lag()                                       # tick 里每拍看一次
            self.assertEqual(in_use(m), (0.3, 0.3, (0.3, 0.3)))

    def test_out_of_range_is_refused_and_not_saved(self):
        with tempfile.TemporaryDirectory() as tmp:
            m = mission(tmp)
            for bad in (0.05, 1.2, float('nan'), 'x', None):
                with self.subTest(bad=bad):
                    ok, msg = set_lag(m, bad)
                    self.assertFalse(ok)
            self.assertFalse(os.path.exists(os.path.join(tmp, 'track_lag.json')))
            self.assertEqual(in_use(m), (0.5, 0.5, (0.5, 0.5)))

    def test_bad_saved_file_falls_back_to_the_rule(self):
        with tempfile.TemporaryDirectory() as tmp:
            for content in ('{"max_deg": 3.0}', 'not json', '{}'):
                with self.subTest(content=content):
                    with open(os.path.join(tmp, 'track_lag.json'), 'w', encoding='utf-8') as fh:
                        fh.write(content)
                    self.assertEqual(in_use(mission(tmp))[0], 0.5)

    def test_status_shows_the_live_lag_of_the_running_tracker(self):
        with tempfile.TemporaryDirectory() as tmp:
            m = mission(tmp)
            m.phase = 'RUNNING'
            m.tracker._track_lag = type('L', (), {'lag': math.radians(0.42)})()
            self.assertAlmostEqual(m.status()['track_lag']['deg'], 0.42, places=2)


class AppLink(unittest.TestCase):
    def test_parse(self):
        cmd = app_link.parse_command(json.dumps(dict(type='route', action='track_lag', max_deg=0.6, id='a1')))
        self.assertEqual((cmd['action'], cmd['max_deg'], cmd['id']), ('track_lag', 0.6, 'a1'))
        for bad in (dict(max_deg=1.5, id='a1'), dict(max_deg=0.0, id='a1'), dict(max_deg='0.5', id='a1'),
                    dict(max_deg=True, id='a1'), dict(max_deg=0.5)):
            with self.subTest(bad=bad), self.assertRaises(app_link.CommandError):
                app_link.parse_command(json.dumps(dict(type='route', action='track_lag', **bad)))

    def test_telemetry(self):
        ln = dict(phase='RUNNING', _rx_monotonic=100.0, track_lag=dict(deg=0.3137, max_deg=0.5, saved_max_deg=0.7, follow_m=1.5,
                                                           min_deg=0.1, max_allowed_deg=1.0))
        out = app_link.line_telemetry(ln, 100.0)['track_lag']
        self.assertEqual(out, dict(deg=0.31, max_deg=0.5, saved_max_deg=0.7, follow_m=1.5, min_deg=0.1, max_allowed_deg=1.0))
        self.assertIsNone(app_link.line_telemetry(dict(phase='IDLE', _rx_monotonic=100.0), 100.0)['track_lag'])   # 旧车端没有

    def test_web_server_forwards_max_deg(self):
        src = (ROOT / 'radar_system' / 'radar_web_server.py').read_text(encoding='utf-8')
        forward = src[src.index('def route_command'):src.index('def voltage_cb')]
        self.assertIn("'max_deg'", forward)

    def test_route_fixture_carries_the_field(self):
        tel = json.loads((ROOT / 'tests' / 'fixtures' / 'app_protocol' / 'tel_route_sample.json').read_text(encoding='utf-8'))
        self.assertEqual(tel['line']['track_lag']['max_deg'], 0.5)
        self.assertEqual(tel['line']['track_lag']['saved_max_deg'], 0.7)


if __name__ == '__main__':
    unittest.main()
