"""LN-160 接成车的定位来源（2026-12-01）：仪器读数 → 场地坐标、A/B 设站、质量门槛、坐标系失效、
ln160 节点 → 全站仪定位节点 → 走直线节点的转发和开始作业检查、App 指令和遥测。

用户定的：仪器即原点（不用设站就能采门柱建场）、A/B 设站照搬 LaserLevelControl、失效规则照搬但蓝牙断了再连上
继续用不作废、只有 valid / averaging 出点、没设站 / 没锁定 / 数据超过 2 s 不能开始作业。
蓝牙用假的（socketpair 当 RFCOMM），不碰真硬件。
"""
import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT / 'tests'), str(ROOT)]

import ros_stubs  # noqa: E402

ros_stubs.install()

import app_link  # noqa: E402
import ln160  # noqa: E402
import ln160_node  # noqa: E402
import ln160_station as st  # noqa: E402
import total_station as ts  # noqa: E402
import user_rules as rules  # noqa: E402
from test_ln160 import Clock, FakeBluez, frame  # noqa: E402


def mfild(distance=12.0, v=0.25, h=0.0, tracking=2, rotation=0, tilt=1, leveling=0, average=0, v_status=0):
    """一帧 MFILD 的 dict（同 ln160.parse_mfild 的结果，质量按它的判定算）。"""
    fields = ['%.4f' % distance if distance is not None else '', '%.8f' % v, '%.8f' % h,
              '2', str(tracking), str(rotation), str(tilt), str(leveling), str(average), str(v_status)]
    return ln160.parse_mfild(fields)


def mfild_frame(distance, v, h, tracking=2, tilt=1, leveling=0):
    return frame('@MFILD,%.4f,%.8f,%.8f,2,%d,0,%d,%d,0,0,' % (distance, v, h, tracking, tilt, leveling))


def observe(station, point, clockwise=True):
    """场地里的棱镜中心 → 这台仪器（设站 station）读到的 (斜距, 天顶角圈, 水平角圈)，用来造已知几何的读数。"""
    de, dn, dz = point[0] - station.east, point[1] - station.north, point[2] - station.elevation
    a = math.radians(station.zero_azimuth_deg)
    co, si = math.cos(a), math.sin(a)
    # from_instrument 的逆：场地 → 仪器系（水平角 0 当北）
    ie, in_ = de * co - dn * si, dn * co + de * si
    hd = math.hypot(ie, in_)
    d = math.hypot(hd, dz)
    v = math.atan2(hd, dz) / (2 * math.pi)
    h = math.atan2(ie, in_) / (2 * math.pi)
    if not clockwise:
        h = -h
    return d, v, h % 1.0


class Geometry(unittest.TestCase):
    def test_instrument_vector_known_directions(self):
        for h, cw, want in ((0.0, True, (0, 10, 0)), (0.25, True, (10, 0, 0)), (0.5, True, (0, -10, 0)),
                            (0.75, True, (-10, 0, 0)), (0.25, False, (-10, 0, 0)), (0.75, False, (10, 0, 0))):
            with self.subTest(h=h, clockwise=cw):
                got = st.instrument_vector(10.0, 0.25, h, cw)      # 天顶角 90°：水平
                for g, w in zip(got, want):
                    self.assertAlmostEqual(g, w, places=9)

    def test_zenith_gives_height(self):
        e, n, z = st.instrument_vector(10.0, 72.0 / 360.0, 0.0)
        self.assertAlmostEqual(z, 10.0 * math.cos(math.radians(72.0)), places=9)
        self.assertAlmostEqual(n, 10.0 * math.sin(math.radians(72.0)), places=9)
        self.assertAlmostEqual(e, 0.0, places=9)

    def test_instrument_origin_is_identity(self):
        self.assertEqual(st.INSTRUMENT_ORIGIN.locate(5.0, 0.25, 0.25), st.instrument_vector(5.0, 0.25, 0.25))

    def test_station_rotates_and_translates(self):
        s = st.Station(100.0, 200.0, 10.0, 90.0)              # 水平角 0 方向指东
        e, n, z = s.locate(10.0, 0.25, 0.0)
        self.assertAlmostEqual(e, 110.0, places=9)
        self.assertAlmostEqual(n, 200.0, places=9)
        self.assertAlmostEqual(z, 10.0, places=9)
        e, n, _ = s.locate(10.0, 0.25, 0.25)                   # 再顺时针 90°：南
        self.assertAlmostEqual(e, 100.0, places=9)
        self.assertAlmostEqual(n, 190.0, places=9)

    def test_station_matches_laserlevelcontrol_locate(self):
        # LaserLevelControl StationSetup.locate：azimuth = h·2π + zero，E = e0 + hd·sin(az)，N = n0 + hd·cos(az)
        rng = random.Random(3)
        for _ in range(50):
            s = st.Station(rng.uniform(-500, 500), rng.uniform(-500, 500), rng.uniform(-5, 5), rng.uniform(0, 360))
            d, v, h = rng.uniform(1, 120), rng.uniform(0.2, 0.3), rng.random()
            az = h * 2 * math.pi + math.radians(s.zero_azimuth_deg)
            hd = d * math.sin(v * 2 * math.pi)
            want = (s.east + hd * math.sin(az), s.north + hd * math.cos(az), s.elevation + d * math.cos(v * 2 * math.pi))
            for g, w in zip(s.locate(d, v, h), want):
                self.assertAlmostEqual(g, w, places=7)

    def test_observe_helper_roundtrips(self):
        s = st.Station(12.0, -7.0, 1.5, 233.0)
        for cw in (True, False):
            d, v, h = observe(s, (30.0, 40.0, 0.4), cw)
            for g, w in zip(s.locate(d, v, h, cw), (30.0, 40.0, 0.4)):
                self.assertAlmostEqual(g, w, places=9)

    def test_bad_station_values(self):
        for bad in ((math.nan, 0, 0, 0), (0, 0, 0, math.inf), (2e8, 0, 0, 0), (0, 0, 2e5, 0), ('1', 0, 0, 0)):
            with self.assertRaises(ValueError):
                st.Station(*bad)


class Resection(unittest.TestCase):
    TRUE = st.Station(512.30, 1288.75, 3.215, 147.25)
    A, B, C = (500.0, 1300.0, 2.0), (540.0, 1310.0, 2.2), (520.0, 1260.0, 1.9)

    def local(self, p):
        d, v, h = observe(self.TRUE, p)
        return st.instrument_vector(d, v, h)

    def test_ab_recovers_station(self):
        r = st.resect([self.A, self.B], [self.local(self.A), self.local(self.B)])
        self.assertTrue(r['passed'])
        self.assertFalse(r['has_check'])
        self.assertIsNone(r['check_horizontal_m'])
        s = r['station']
        for g, w in zip((s.east, s.north, s.elevation, s.zero_azimuth_deg), (512.30, 1288.75, 3.215, 147.25)):
            self.assertAlmostEqual(g, w, places=7)

    def test_c_check_passes_and_fails(self):
        r = st.resect([self.A, self.B, self.C], [self.local(p) for p in (self.A, self.B, self.C)])
        self.assertTrue(r['passed'] and r['has_check'])
        self.assertLess(r['check_horizontal_m'], 1e-6)
        off = (self.C[0] + 0.006, self.C[1], self.C[2])        # C 已知值错 6 mm
        r = st.resect([self.A, self.B, off], [self.local(p) for p in (self.A, self.B, self.C)])
        self.assertEqual(r['failure'], 'check')
        self.assertFalse(r['passed'])
        off = (self.C[0], self.C[1], self.C[2] + 0.006)        # 高程错 6 mm
        self.assertEqual(st.resect([self.A, self.B, off], [self.local(p) for p in (self.A, self.B, self.C)])['failure'],
                         'check')

    def test_fit_errors(self):
        b = (self.B[0] + 0.006, self.B[1], self.B[2])          # B 已知值错 6 mm：基线差超 5 mm
        self.assertEqual(st.resect([self.A, b], [self.local(self.A), self.local(self.B)])['failure'], 'fit')
        b = (self.B[0], self.B[1], self.B[2] + 0.012)          # 高程差 12 mm：拟合误差 6 mm
        self.assertEqual(st.resect([self.A, b], [self.local(self.A), self.local(self.B)])['failure'], 'fit')
        b = (self.B[0] + 0.003, self.B[1], self.B[2])          # 3 mm 以内通过
        self.assertTrue(st.resect([self.A, b], [self.local(self.A), self.local(self.B)])['passed'])

    def test_baseline_and_invalid(self):
        near = (self.A[0] + 0.5, self.A[1], self.A[2])
        self.assertEqual(st.resect([self.A, near], [self.local(self.A), self.local(near)])['failure'], 'baseline')
        c_near = (self.A[0] + 0.5, self.A[1] + 0.2, self.A[2])
        self.assertEqual(st.resect([self.A, self.B, c_near], [self.local(p) for p in (self.A, self.B, c_near)])
                         ['failure'], 'baseline')
        self.assertEqual(st.resect([self.A], [self.local(self.A)])['failure'], 'invalid')
        self.assertEqual(st.resect([self.A, (math.nan, 0, 0)], [self.local(self.A)] * 2)['failure'], 'invalid')

    def test_relocated_instrument_keeps_site_coordinates(self):
        # 仪器换位置重新架设：同一个场地点在两次设站下换算出来一样（之前画的线还对得上）
        other = st.Station(470.0, 1330.0, 2.9, 12.0)
        loc2 = []
        for p in (self.A, self.B):
            d, v, h = observe(other, p)
            loc2.append(st.instrument_vector(d, v, h))
        s2 = st.resect([self.A, self.B], loc2)['station']
        goal = (531.4, 1281.2, 2.05)
        g1 = self.TRUE.locate(*observe(self.TRUE, goal))
        g2 = s2.locate(*observe(other, goal))
        for a, b in zip(g1, g2):
            self.assertAlmostEqual(a, b, places=6)


class CaptureRules(unittest.TestCase):
    def test_static_capture_completes(self):
        c = st.Capture('A', 0.0)
        for i in range(16):
            c.add(i * 0.1, 1.0 + 0.001 * (i % 3), 2.0, 0.5)
        self.assertEqual(c.state, 'done')
        self.assertAlmostEqual(c.result[1], 2.0)
        self.assertEqual(c.status(2.0)['samples'], 16)

    def test_needs_ten_samples_and_1_5_s(self):
        c = st.Capture('A', 0.0)
        for i in range(10):
            c.add(i * 0.1, 1.0, 2.0, 0.5)                        # 10 个但只 0.9 s
        self.assertEqual(c.state, 'capturing')
        c = st.Capture('A', 0.0)
        for t in (0.0, 0.8, 1.6):
            c.add(t, 1.0, 2.0, 0.5)                              # 1.6 s 但只 3 个
        self.assertEqual(c.state, 'capturing')

    def test_moving_prism_never_completes_and_times_out(self):
        c = st.Capture('A', 0.0)
        for i in range(100):
            c.add(i * 0.1, 0.01 * i, 2.0, 0.5)                   # 每 0.1 s 走 1 cm
        self.assertEqual(c.state, 'capturing')
        c.tick(10.5)
        self.assertEqual(c.state, 'failed')

    def test_gap_restarts_count(self):
        c = st.Capture('A', 0.0)
        for i in range(8):
            c.add(i * 0.1, 1.0, 2.0, 0.5)
        for i in range(8):
            c.add(2.0 + i * 0.1, 1.0, 2.0, 0.5)                 # 缺口 1.3 s：前 8 个不算
        self.assertEqual(c.state, 'capturing')
        self.assertEqual(c.status(3.0)['samples'], 8)


class Manager(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = str(Path(self.tmp.name) / 'ln160_station.json')
        self.m = st.StationManager(self.path)

    def tearDown(self):
        self.tmp.cleanup()

    def test_no_station_no_point(self):
        self.assertIsNone(self.m.on_mfild(mfild(), 1.0, 1.0))
        self.assertEqual(self.m.status(1.0)['reason'], '还没设站')

    def test_automatic_origin_is_applied_once_and_keeps_the_frame(self):
        manager = st.StationManager()
        self.assertTrue(manager.command({'action': 'auto_origin'}, 1.0, 10.0)[0])
        self.assertFalse(manager.command({'action': 'auto_origin'}, 2.0, 11.0)[0])
        self.assertEqual(manager.applied_at, 10.0)
        manager.invalidate('仪器已移动')
        self.assertFalse(manager.command({'action': 'auto_origin'}, 3.0, 12.0)[0])
        self.assertFalse(manager.valid)

    def test_instrument_origin_outputs_site_point(self):
        ok, _ = self.m.command({'action': 'origin'}, 1.0, 1000.0)
        self.assertTrue(ok)
        p = self.m.on_mfild(mfild(10.0, 0.25, 0.25), 2.0, 1001.0)
        self.assertAlmostEqual(p['east'], 10.0)
        self.assertAlmostEqual(p['north'], 0.0)
        self.assertEqual((p['t_mono'], p['mode'], p['quality']), (2.0, 'instrument', 'valid'))

    def test_quality_gate_no_point_and_no_hold(self):
        self.m.command({'action': 'origin'}, 1.0, 1000.0)
        self.assertIsNotNone(self.m.on_mfild(mfild(), 2.0, 2.0))
        for bad in (mfild(tracking=3), mfild(tracking=0), mfild(distance=None), mfild(v_status=1),
                    mfild(distance=0.5), mfild(rotation=1, tracking=0)):
            with self.subTest(q=bad['quality']):
                self.assertIsNone(self.m.on_mfild(bad, 3.0, 3.0))   # 不出点，也不沿用上一点
        self.assertTrue(self.m.valid)                               # 失锁不作废
        self.assertIsNotNone(self.m.on_mfild(mfild(average=1), 4.0, 4.0))   # averaging 能用（用户 12-01）
        only_valid = st.StationManager(None, qualities=('valid',))
        only_valid.command({'action': 'origin'}, 1.0, 1.0)
        self.assertIsNone(only_valid.on_mfild(mfild(average=1), 4.0, 4.0))

    def test_instrument_error_no_point(self):
        self.m.command({'action': 'origin'}, 1.0, 1000.0)
        d = ln160.parse_mfild(['E200', '0.25', '0.1', '2', '2', '0', '1', '0', '0', '0'])
        self.assertEqual(d['quality'], 'error')
        self.assertIsNone(self.m.on_mfild(d, 2.0, 2.0))

    def test_tilt_and_leveling_reject_points_without_changing_frame(self):
        self.m.command({'action': 'origin'}, 1.0, 1000.0)
        before = self.m.on_mfild(mfild(), 1.5, 1.5)
        for bad in (mfild(tilt=0), mfild(leveling=1)):
            self.assertIsNone(self.m.on_mfild(bad, 2.0, 2.0))
            self.assertTrue(self.m.valid)
            after = self.m.on_mfild(mfild(), 3.0, 3.0)
            self.assertEqual(after['frame'], before['frame'])
            self.assertEqual(after['generation'], before['generation'])
            self.assertEqual((after['east'], after['north']), (before['east'], before['north']))

    def test_reconnect_keeps_frame_and_reports_gap(self):
        self.m.command({'action': 'origin'}, 1.0, 1000.0)
        self.m.connected(1.0, 1000.0)
        self.m.disconnected(10.0)
        self.assertEqual(self.m.status(12.0)['disconnected_s'], 2.0)
        self.m.connected(17.5, 1016.5)
        self.assertTrue(self.m.valid)                                # 用户 12-01：断了再连上继续用
        self.assertEqual(self.m.gap, {'seconds': 7.5, 'at': 1016.5, 'kind': 'bluetooth'})
        self.assertIsNotNone(self.m.on_mfild(mfild(), 18.0, 1017.0))

    def test_operator_interruptions_keep_frame_and_settings_can_invalidate(self):
        self.m.command({'action': 'origin'}, 1.0, 1000.0)
        for kind in ('leveling', 'stop_tracking', 'disconnect'):
            self.assertFalse(self.m.operator_event(kind))
            self.assertTrue(self.m.valid)
            self.assertEqual(self.m.applied_at, 1000.0)
        self.assertTrue(self.m.operator_event('settings'))
        self.assertFalse(self.m.valid)

    def test_persists_across_restart(self):
        self.m.command({'action': 'manual', 'east': 5.0, 'north': 6.0, 'elevation': 1.0, 'zero_azimuth_deg': 30.0},
                       1.0, 1000.0)
        self.m.command({'action': 'known', 'point': 'A', 'east': 1.0, 'north': 2.0, 'z': 0.0, 'prism_height': 1.0},
                       1.0, 1000.0)
        again = st.StationManager(self.path)
        self.assertEqual((again.mode, again.valid), ('manual', True))
        self.assertEqual(again.station, st.Station(5.0, 6.0, 1.0, 30.0))
        self.assertEqual(again.gap['kind'], 'restart')               # 车端重启期间仪器状态未知：如实提示
        self.assertEqual(again.known['A']['prism_height'], 1.0)
        self.m.invalidate('仪器在整平')
        again = st.StationManager(self.path)
        self.assertEqual((again.valid, again.reason, again.applied_at), (True, None, 1000.0))
        self.assertEqual(again.station, st.Station(5.0, 6.0, 1.0, 30.0))
        again.invalidate('已更换全站仪，请重新设站')
        self.assertFalse(st.StationManager(self.path).valid)
        broken = Path(self.tmp.name) / 'broken.json'
        broken.write_text('{"mode":"manual","station":{"east":"x"},"valid":true}', encoding='utf-8')
        self.assertEqual(st.StationManager(str(broken)).mode, 'none')

    def capture(self, name, true_station, point, t0):
        ok, msg = self.m.command({'action': 'capture', 'point': name}, t0, t0)
        self.assertTrue(ok, msg)
        d, v, h = observe(true_station, point)
        for i in range(20):
            self.m.on_mfild(mfild(d, v, h), t0 + 0.1 * i, t0 + 0.1 * i)
        self.assertEqual(self.m.capture.state, 'done')

    def test_ab_station_flow(self):
        true = st.Station(10.0, 20.0, 1.2, 75.0)
        a, b = (0.0, 0.0, 0.0), (30.0, 5.0, 0.1)
        for name, p in (('A', a), ('B', b)):
            ok, _ = self.m.command({'action': 'known', 'point': name, 'east': p[0], 'north': p[1], 'z': p[2] - 1.0,
                                    'prism_height': 1.0}, 0.0, 0.0)
            self.assertTrue(ok)
        self.assertEqual(self.m.command({'action': 'apply'}, 0.0, 0.0), (False, '先采集 A、B 两个控制点'))
        self.assertFalse(self.m.command({'action': 'capture', 'point': 'C'}, 0.0, 0.0)[0])   # C 没填已知值
        self.capture('A', true, a, 1.0)
        self.capture('B', true, b, 5.0)
        sol = self.m.status(9.0)['solution']
        self.assertTrue(sol['passed'])
        self.assertLess(sol['baseline_mm'], 0.01)
        ok, msg = self.m.command({'action': 'apply'}, 9.0, 9.0)
        self.assertTrue(ok, msg)
        self.assertIn('没有 C 点独立检核', msg)
        self.assertEqual(self.m.mode, 'resection')
        p = self.m.on_mfild(mfild(*observe(true, (12.0, 30.0, 0.5))), 10.0, 10.0)
        # 读数按仪器输出的位数取整（斜距 0.1 mm），差在 0.1 mm 以内
        self.assertAlmostEqual(p['east'], 12.0, places=4)
        self.assertAlmostEqual(p['north'], 30.0, places=4)
        self.assertAlmostEqual(p['z'], 0.5, places=4)

    def test_bad_c_blocks_apply_and_known_edit_drops_observation(self):
        true = st.Station(0.0, 0.0, 0.0, 0.0)
        pts = {'A': (0.0, 10.0, 0.0), 'B': (10.0, 0.0, 0.0), 'C': (-8.0, -6.0, 0.0)}
        for name, p in pts.items():
            self.m.command({'action': 'known', 'point': name, 'east': p[0] + (0.01 if name == 'C' else 0.0),
                            'north': p[1], 'z': p[2], 'prism_height': 0.0}, 0.0, 0.0)
        for i, (name, p) in enumerate(pts.items()):
            self.capture(name, true, p, 1.0 + 4 * i)
        self.assertEqual(self.m.status(20.0)['solution']['failure'], 'check')
        ok, msg = self.m.command({'action': 'apply'}, 20.0, 20.0)
        self.assertFalse(ok)
        self.assertIn('C 点检核', msg)
        # 改 C 的已知值：C 的旧采集作废，只剩 A/B，可以应用（无检核）
        self.m.command({'action': 'known', 'point': 'C', 'east': -8.0, 'north': -6.0, 'z': 0.0, 'prism_height': 0.0},
                       21.0, 21.0)
        self.assertNotIn('C', self.m.observed)
        self.assertTrue(self.m.command({'action': 'apply'}, 21.0, 21.0)[0])

    def test_disconnect_drops_observations_and_capture(self):
        self.m.command({'action': 'known', 'point': 'A', 'east': 0, 'north': 0, 'z': 0, 'prism_height': 0}, 0, 0)
        self.m.command({'action': 'capture', 'point': 'A'}, 0.0, 0.0)
        self.m.disconnected(0.5)
        self.assertEqual(self.m.capture.state, 'failed')
        self.assertFalse(self.m.command({'action': 'capture', 'point': 'A'}, 1.0, 1.0, connected=False)[0])

    def test_bad_commands(self):
        for bad in ({'action': 'fly'}, {'action': 'known', 'point': 'D'},
                    {'action': 'known', 'point': 'A', 'east': 'x', 'north': 0, 'z': 0, 'prism_height': 0},
                    {'action': 'manual', 'east': 0, 'north': 0, 'elevation': 0, 'zero_azimuth_deg': math.nan}):
            with self.subTest(bad=bad):
                self.assertFalse(self.m.command(bad, 0.0, 0.0)[0])

    def test_hz_direction_switch(self):
        ccw = st.StationManager(None, clockwise=False)
        ccw.command({'action': 'origin'}, 0.0, 0.0)
        p = ccw.on_mfild(mfild(10.0, 0.25, 0.25), 1.0, 1.0)
        self.assertAlmostEqual(p['east'], -10.0)                    # 逆时针：水平角 90° 在西


class WorkerForwarding(unittest.TestCase):
    """ln160 节点（蓝牙线程）：MFILD → 场地点队列；App 设站指令；操作员动作作废；重连不作废。"""

    def setUp(self):
        import socket
        self.tmp = tempfile.TemporaryDirectory()
        self.bluez = FakeBluez(paired=True)
        self.peers = []

        def open_rfcomm(addr, ch):
            car, inst = socket.socketpair()
            car.setblocking(False)
            self.peers.append(inst)
            return car

        self.clock = Clock()
        self.worker = ln160_node.Ln160Worker(state_path=str(Path(self.tmp.name) / 'ln160.json'),
                                             bluez_factory=lambda: self.bluez, open_rfcomm=open_rfcomm,
                                             sdp_channel=lambda a: 1, clock=self.clock, wall=self.clock)

    def tearDown(self):
        self.worker.stop()
        for p in self.peers:
            p.close()
        self.tmp.cleanup()

    def steps(self, n=3):
        for _ in range(n):
            self.worker.step()

    def connect(self):
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6', 'name': 'LN-160'})
        self.steps(2)
        self.assertEqual(self.worker.state, 'connected')
        return self.peers[-1]

    def drain(self):
        out = []
        while not self.worker.site_points.empty():
            out.append(self.worker.site_points.get_nowait())
        return out

    def test_changing_instruments_requires_new_station(self):
        self.connect()
        self.worker.command({'op': 'station', 'action': 'origin'})
        self.steps(1)
        self.assertTrue(self.worker.station.valid)
        self.worker.command({'op': 'connect', 'address': '00:11:22:33:44:55'})
        self.steps(2)
        self.assertFalse(self.worker.station.valid)
        self.assertIn('更换', self.worker.station.reason)

    def test_station_path_next_to_state(self):
        self.assertEqual(self.worker.station.path, str(Path(self.tmp.name) / 'ln160_station.json'))

    def test_points_only_after_station_and_only_valid(self):
        inst = self.connect()
        inst.sendall(mfild_frame(10.0, 0.25, 0.25))
        self.steps()
        self.assertEqual(self.drain(), [])                            # 没设站：不出点
        self.worker.command({'op': 'station', 'action': 'origin', 'id': 'o1'})
        self.steps(1)
        self.assertTrue(any(r.get('id') == 'o1' and r['ok'] for r in self.worker.results))
        self.clock.t += 0.05
        inst.sendall(mfild_frame(10.0, 0.25, 0.25) + mfild_frame(10.0, 0.25, 0.0, tracking=3))
        self.steps()
        pts = self.drain()
        self.assertEqual(len(pts), 1)                                 # 失锁那帧不出
        self.assertAlmostEqual(pts[0]['east'], 10.0, places=6)
        self.assertEqual(pts[0]['t_mono'], self.clock.t)              # 本机单调时钟收到时刻
        self.worker._publish_snapshot()
        snap = self.worker.status()
        self.assertEqual((snap['station']['mode'], snap['station']['valid']), ('instrument', True))

    def test_operator_leveling_keeps_station(self):
        self.connect()
        self.worker.command({'op': 'station', 'action': 'origin'})
        self.worker.command({'op': 'send', 'cmd': 'LSLON', 'params': []})
        self.steps(1)
        self.assertTrue(self.worker.station.valid)
        self.assertFalse(any(r['cmd'] == 'station' and '作废' in r['message'] for r in self.worker.results))

    def test_stop_tracking_and_disconnect_keep_station(self):
        for msg in ({'op': 'send', 'cmd': 'SMOTR', 'params': []},
                    {'op': 'settings', 'settings': {'buzzer': 1, 'power_off': 4, 'prism_type': 1, 'diameter': 34,
                                                    'constant': -7, 'temperature': 15, 'pressure': 1013}},
                    {'op': 'disconnect'}):
            with self.subTest(op=msg['op']):
                if self.worker.session is None:
                    self.connect()
                self.worker.command({'op': 'station', 'action': 'origin'})
                self.worker.command(msg)
                self.steps(1)
                self.assertEqual(self.worker.station.valid, msg['op'] != 'settings')

    def test_bluetooth_drop_keeps_frame(self):
        inst = self.connect()
        self.worker.command({'op': 'station', 'action': 'origin'})
        self.steps(1)
        inst.close()
        self.steps()
        self.assertEqual(self.worker.state, 'waiting')
        self.clock.t += 4.0
        self.steps(2)
        self.assertEqual(self.worker.state, 'connected')
        self.assertTrue(self.worker.station.valid)                    # 用户 12-01：不作废
        self.assertEqual(self.worker.station.gap['kind'], 'bluetooth')
        self.assertGreaterEqual(self.worker.station.gap['seconds'], 4.0)
        self.peers[-1].sendall(mfild_frame(5.0, 0.25, 0.0))
        self.steps()
        self.assertEqual(len(self.drain()), 1)


class TotalStationLn160Input(unittest.TestCase):
    """全站仪定位节点（TS_INPUT = 'ln160'）：不开蓝牙，订阅 ln160 的场地点和状态。"""

    def node(self, now=100.0, wall=5000.0):
        import total_station_node
        self.now = now
        return total_station_node.TotalStationNode(clock=lambda: self.now, input_kind='ln160', wall=lambda: wall)

    @staticmethod
    def ln_status(wall=5000.0, quality='valid', valid=True, mode='instrument', state='connected'):
        return NS(data=json.dumps({'t': wall, 'state': state, 'hz': 20.0, 'error': None,
                                   'mfild': {'quality': quality, 'quality_text': '有效', 'age_s': 0.05},
                                   'station': {'mode': mode, 'mode_text': '仪器即原点', 'valid': valid,
                                               'reason': None if valid else '仪器在整平', 'generation': 3,
                                               'gap': None, 'hz_clockwise': True}}))

    def test_no_bluetooth_and_subscribes(self):
        n = self.node()
        self.assertIsNone(n.link)
        self.assertIsNone(n.reader)
        topics = [t for t, _ in n.subscriptions_]
        self.assertIn('/ln160/site_point', topics)
        self.assertIn('/ln160/status', topics)

    def test_site_point_becomes_gnss_fix(self):
        n = self.node()
        sent = n.on_site_point(NS(data=json.dumps({'t_mono': 99.95, 'east': 3.0, 'north': 4.0, 'z': 0.8,
                                                   'quality': 'valid', 'mode': 'instrument', 'generation': 3})))
        self.assertEqual(sent, 1)
        m = json.loads(n.publishers_['/gnss/raw'].sent[-1].data)
        self.assertEqual((m['kind'], m['source'], m['antenna_mode']), ('fix', 'TOTAL_STATION', 'single'))
        self.assertAlmostEqual(m['t'], 99.95 - rules.TS_LATENCY_S)
        self.assertEqual(m['t_rx'], 99.95)
        self.assertEqual(m['ln160']['generation'], 3)
        frame_ = ts.TotalStationStream().frame
        lat, lon = frame_.geodetic(3.0, 4.0)
        self.assertAlmostEqual(m['lat'], lat, places=12)
        self.assertAlmostEqual(m['lon'], lon, places=12)
        # 融合换回本地坐标是原样（东 3、北 4）
        import gnss_fusion as gf
        e, nn = gf._Frame(rules.TS_ORIGIN_LAT, rules.TS_ORIGIN_LON, rules.TS_ORIGIN_HEIGHT_M).local(m['lat'], m['lon'])[:2]
        self.assertAlmostEqual(e, 3.0, places=6)
        self.assertAlmostEqual(nn, 4.0, places=6)

    def test_stale_or_bad_site_points_dropped(self):
        n = self.node()
        for data in ('x', json.dumps({'t_mono': 98.0, 'east': 1, 'north': 1, 'z': 0}),
                     json.dumps({'t_mono': 99.9, 'east': 'NaN', 'north': 1, 'z': 0}),
                     json.dumps({'t_mono': 99.9, 'north': 1, 'z': 0})):
            self.assertEqual(n.on_site_point(NS(data=data)), 0)
        self.assertEqual(n.site_rejected, 4)
        self.assertEqual(n.publishers_['/gnss/raw'].sent, [])

    def test_status_carries_lock_station_and_start_problem(self):
        n = self.node()
        s = n.status()
        self.assertEqual(s['total_station']['start_problem'], '全站仪节点（ln160）没运行，收不到全站仪状态')
        n.on_ln160_status(self.ln_status())
        self.assertEqual(n.status()['total_station']['start_problem'], '还没收到全站仪定位点')
        n.on_site_point(NS(data=json.dumps({'t_mono': 99.95, 'east': 3.0, 'north': 4.0, 'z': 0.8})))
        s = n.status()
        self.assertIsNone(s['total_station']['start_problem'])
        self.assertTrue(s['total_station']['connected'])
        self.assertEqual(s['total_station']['ln160']['station']['mode'], 'instrument')
        self.now = 102.5
        self.assertIn('没更新', n.status()['total_station']['start_problem'])

    def test_text_input_still_available(self):
        import total_station_node
        n = total_station_node.TotalStationNode(link=mock.Mock(kind='serial', name='/dev/x'), clock=lambda: 1.0,
                                                start=False, input_kind='text')
        self.assertEqual(n.feed_bytes(b'1,2,3\n', 1.0), 1)
        self.assertEqual(n.status(1.0)['total_station']['input'], 'text')
        with self.assertRaises(ValueError):
            total_station_node.TotalStationNode(input_kind='serial', start=False)


class StartProblem(unittest.TestCase):
    def summary(self, **kw):
        base = {'state': 'connected', 'error': None, 'status_age_s': 0.2, 'quality': 'valid',
                'station': {'mode': 'instrument', 'valid': True, 'reason': None}}
        base.update(kw)
        return base

    def test_reasons(self):
        p = ts.start_problem
        self.assertIsNone(p(self.summary(), 0.1, 2.0))
        self.assertIn('没运行', p(None, 0.1, 2.0))
        self.assertIn('没更新', p(self.summary(status_age_s=3.0), 0.1, 2.0))
        self.assertEqual(p(self.summary(state='waiting', error='全站仪没开机或不在蓝牙范围内'), 0.1, 2.0),
                         '全站仪没连上：全站仪没开机或不在蓝牙范围内')
        self.assertIn('还没设站', p(self.summary(station={'mode': 'none', 'valid': False}), 0.1, 2.0))
        self.assertIn('坐标系已失效（仪器在整平）',
                      p(self.summary(station={'mode': 'instrument', 'valid': False, 'reason': '仪器在整平'}), 0.1, 2.0))
        self.assertEqual(p(self.summary(quality='tracking_lost'), 0.1, 2.0), '没锁定棱镜：棱镜失锁（仪器在搜索）')
        self.assertEqual(p(self.summary(), 2.4, 2.0), '全站仪数据 2.4 s 没更新（超过 2 s 不能开始）')
        self.assertEqual(p(self.summary(), None, 2.0), '还没收到全站仪定位点')
        self.assertIsNone(p(self.summary(quality='averaging'), 0.1, 2.0))
        self.assertIn('没锁定棱镜', p(self.summary(quality='averaging'), 0.1, 2.0, good=('valid',)))


class PositionModeSwitch(unittest.TestCase):
    def test_switch_and_restart_in_both_directions(self):
        import position_mode as pm
        import line_node
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root / 'position_mode.json'
            rollback = root / 'rollback.json'
            legacy = root / 'previous' / 'radar_system'
            legacy.mkdir(parents=True)
            (legacy / 'user_rules.py').write_text("POSITION_SOURCE = 'total_station'\n")
            rollback.write_text(json.dumps({'previous': str(legacy.parent)}))
            original = pm.Selection.load(path, rollback=rollback)
            self.assertEqual((original.source, original.mission_dir), ('total_station', root))
            for target in ('gnss', 'total_station'):
                receiver = pm.Selection.load(path)
                fake = NS(selection=receiver, imu_switch_blocker=lambda: None, publish_status=lambda: None)
                raw = {'type': 'position_mode', 'source': target, 'id': 'switch'}
                cmd = app_link.parse_command(json.dumps(raw))
                with self.assertRaises(pm.ModeChanged):
                    line_node.LineNode.on_command(fake, NS(data=json.dumps(dict(cmd, cmd=cmd['type']))))
                with self.assertRaises(pm.ModeChanged):
                    receiver.check()
                applied = pm.Selection.load(path)
                self.assertEqual(applied.source, target)
                self.assertEqual(applied.mission_dir, root if target == 'total_station' else root / 'gnss')
                applied.check()
                self.assertFalse(applied.select(target))
            self.assertEqual(pm.Selection.load(root / 'new.json', rollback=root / 'absent').source, 'gnss')

    def test_rejected_switch_keeps_mode_and_replies_with_request_id(self):
        import line_node
        node = NS(imu_switch_blocker=lambda: '请先停车', publish_status=lambda: None)
        line_node.LineNode.on_command(node, NS(data='{"cmd":"position_mode","source":"gnss","id":"x"}'))
        self.assertEqual(node.last_result, dict(ok=False, id='x', cmd='position_mode', message='请先停车'))
        for source in ('invalid', None):
            with self.assertRaises(app_link.CommandError):
                app_link.parse_command(json.dumps({'type': 'position_mode', 'source': source, 'id': 'x'}))

    def test_old_source_never_reaches_new_fusion(self):
        import line_node
        for mode in ('gnss', 'total_station'):
            mission = mock.Mock()
            node = NS(position_source=mode, mission=mission)
            for source in ('TOTAL_STATION', 'usb'):
                line_node.LineNode.on_gnss(node, NS(data=json.dumps({'source':source, 'kind':'fix', 't_rx':1.0})))
            self.assertEqual(mission.on_gnss.call_count, 1)
            expected = 'TOTAL_STATION' if mode == 'total_station' else 'usb'
            self.assertEqual(mission.on_gnss.call_args.args[0]['source'], expected)

    def test_active_requires_fresh_matching_receiver_and_fusion(self):
        for mode in ('gnss', 'total_station'):
            snap = {'line': {'_rx_monotonic': 10.0, 'position_mode': mode}}
            def report():
                return app_link.build_telemetry(snap, now=10.0, seq=1)
            self.assertIsNone(report()['position_mode']['active'])
            for other in ('gnss', 'total_station'):
                snap['gnss'] = {'_rx_monotonic': 10.0, 'source': other}
                t = report()
                self.assertEqual(t['position_mode']['active'], mode if other == mode else None)
                self.assertEqual(t['rtk']['stale'], other != mode)
            snap['line']['_rx_monotonic'] = 0.0
            self.assertNotIn('position_mode', report())


class LineNodeGate(unittest.TestCase):
    """走直线节点：全站仪模式下会让车动的指令先过开始作业检查。"""

    def gate(self, status, fix_at, cmd='route_start', now=50.0):
        import line_node
        fake = NS(_ts_status=status, _ts_fix_at=fix_at, position_source=rules.POSITION_SOURCE)
        return line_node.LineNode.ts_start_problem(fake, {'cmd': cmd}, now)

    def test_gate(self):
        good = (49.8, {'total_station': {'start_problem': None}})
        with mock.patch.object(rules, 'POSITION_SOURCE', 'total_station'):
            self.assertIsNone(self.gate(good, 49.9))
            self.assertIn('没有状态', self.gate(None, 49.9))
            self.assertIn('没有状态', self.gate((40.0, good[1]), 49.9))
            self.assertEqual(self.gate((49.8, {'total_station': {'start_problem': '还没设站：…'}}), 49.9), '还没设站：…')
            self.assertIn('2.5 s 没更新', self.gate(good, 47.5))
            self.assertIn('还没收到', self.gate(good, None))
            for cmd in ('stop', 'route_pause', 'route_end', 'route_set', 'route_preview'):
                self.assertIsNone(self.gate(None, None, cmd=cmd))      # 停车类不挡
            for cmd in ('route_orient', 'route_field_start', 'route_resume', 'route_rework', 'route_start_current'):
                self.assertIsNotNone(self.gate(None, None, cmd=cmd))
        self.assertIsNone(self.gate(None, None))                       # 卫星模式不管


class AppLink(unittest.TestCase):
    def test_station_command_parse(self):
        cmd = app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'station', 'action': 'known', 'point': 'A',
                                                 'east': 1, 'north': 2.5, 'z': 0, 'prism_height': 1.2, 'id': 'k'}))
        self.assertEqual(cmd, {'type': 'ln160', 'id': 'k', 'op': 'station', 'action': 'known', 'point': 'A',
                               'east': 1.0, 'north': 2.5, 'z': 0.0, 'prism_height': 1.2})
        self.assertEqual(app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'station', 'action': 'origin'}))
                         ['action'], 'origin')
        for bad in ({'action': 'fly'}, {'action': 'capture', 'point': 'Z'},
                    {'action': 'manual', 'east': 1, 'north': 1, 'elevation': 0},
                    {'action': 'known', 'point': 'A', 'east': True, 'north': 1, 'z': 0, 'prism_height': 0}):
            with self.assertRaises(app_link.CommandError, msg=bad):
                app_link.parse_command(json.dumps(dict(bad, type='ln160', op='station')))

    def test_rtk_telemetry_total_station(self):
        g = {'_rx_monotonic': 9.5, 'source': 'total_station', 'rtk': 'FIXED', 'sats': 0,
             'total_station': {'input': 'ln160', 'connected': True, 'rate_hz': 19.96, 'age_s': 0.04,
                               'start_problem': None, 'latency_s': 0.1,
                               'ln160': {'hz': 20.0, 'quality': 'valid', 'quality_text': '有效',
                                         'station': {'mode': 'instrument', 'mode_text': '仪器即原点', 'valid': True,
                                                     'reason': None, 'gap': {'seconds': 3.0, 'kind': 'bluetooth'}}}}}
        r = app_link.rtk_telemetry(g, 10.0)
        self.assertEqual(r['position_source'], 'total_station')
        t = r['total_station']
        self.assertEqual((t['locked'], t['rate_hz'], t['station']['mode']), (True, 20.0, 'instrument'))
        self.assertEqual(t['station']['gap']['seconds'], 3.0)
        r = app_link.rtk_telemetry({'_rx_monotonic': 9.5, 'rtk': 'FIXED'}, 10.0)
        self.assertEqual((r['position_source'], r['total_station']), ('gnss', None))

    def test_ln160_telemetry_carries_station(self):
        out = app_link.ln160_telemetry({'_rx_monotonic': 9.0, 'state': 'connected', 'station': {'mode': 'none'}}, 10.0)
        self.assertEqual(out['station'], {'mode': 'none'})


class RestationResetsHeading(unittest.TestCase):
    """用户 12-04：定完车头后丢棱镜不用重新定（IMU 顶住）；重新设站换了坐标系才要重新定。"""

    def setup_car(self):
        from test_total_station import Car, mission, orient
        patch = mock.patch.object(rules, 'POSITION_SOURCE', 'total_station')
        patch.start()
        self.addCleanup(patch.stop)
        m, _ = mission()
        car = Car(m, yaw_deg=40.0)
        self.frame = 1000.0
        feed = car.stream.feed
        self.lost = False
        car.stream.feed = lambda data, t: [] if self.lost else [dict(x, ln160={'frame': self.frame})
                                                                for x in feed(data, t)]
        car.run(1.0)
        orient(m, car)
        car.run(2.0)
        return m, car, orient

    @staticmethod
    def yaw_error(m, car):
        d = m._fusion_pose(car.t).yaw - car.yaw
        return abs(math.degrees(math.atan2(math.sin(d), math.cos(d))))

    def test_prism_loss_keeps_heading(self):
        m, car, _ = self.setup_car()
        self.lost = True
        car.run(60.0)
        self.assertNotIn('heading_uninitialized', m._fusion_pose(car.t).reasons)
        self.assertLess(self.yaw_error(m, car), 1.0)
        self.lost = False
        car.run(1.0)
        pose = m._fusion_pose(car.t)
        self.assertTrue(pose.usable_for_control, pose.reasons)
        self.assertFalse(m._needs_orient({'route': {}}, car.t))

    def test_new_station_needs_orient_again(self):
        m, car, orient = self.setup_car()
        self.frame = 2000.0
        car.yaw += math.radians(90.0)      # 新坐标系相对旧的转了 90°，IMU 读数没变
        car.run(1.0)
        self.assertIn('heading_uninitialized', m._fusion_pose(car.t).reasons)
        self.assertIn('重新设站', m.message)
        self.assertTrue(m._needs_orient({'route': {}}, car.t))
        orient(m, car)
        car.run(1.0)
        self.assertLess(self.yaw_error(m, car), 1.0)

    def test_new_station_stops_running_job(self):
        m, car, _ = self.setup_car()
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        fx, fy = m.nozzle or (0.0, 0.0)
        ox, oy = car.x + c * fx - s * fy, car.y + s * fx + c * fy
        ok, msg = m.command({'cmd': 'route_start', 'route': dict(
            kind='path', points=[[ox + d * c, oy + d * s] for d in (6.0, 40.0)], closed=False, laps=1,
            cruise=0.8)}, car.t)
        self.assertTrue(ok, msg)
        for _ in range(600):
            car.run(0.05)
            if m.phase == 'RUNNING' and car.v > 0.6:
                break
        self.assertGreater(car.v, 0.6)
        self.frame = 2000.0
        car.run(3.0)
        self.assertEqual(m.phase, 'IDLE')
        self.assertLess(car.v, 1e-3)
        self.assertIn('重新设站', m.message)

    def test_frame_id_survives_node_restart(self):
        saved = {}
        a = st.StationManager(path='x', save=lambda p, d: saved.update(d), load=lambda p: None)
        a.command({'action': 'origin'}, 1.0, 1234.5)
        b = st.StationManager(path='x', save=lambda p, d: None, load=lambda p: saved)
        frame = dict(quality='valid', distance_m=5.0, v_turns=0.25, h_turns=0.0)
        self.assertEqual((a.on_mfild(frame, 2.0, 1235.0)['frame'], b.on_mfild(frame, 2.0, 1300.0)['frame']),
                         (1234.5, 1234.5))


if __name__ == '__main__':
    unittest.main()


class LostDataStops(unittest.TestCase):
    """用户 12-02「用全站仪 2s 没数据就要停车」：作业中全站仪断点，2 s 内推算接着走，满 2 s 停喷、原地停车，
    点恢复后自动继续；提示说全站仪，不说卫星。用 test_total_station 的直线车（车端真实融合 + 任务层）。"""

    def test_stops_within_2_s_and_resumes(self):
        import line_mission
        from test_total_station import Car, mission
        self.assertEqual(rules.TS_LOST_STOP_S, 2.0)
        with mock.patch.object(rules, 'POSITION_SOURCE', 'total_station'):
            m, fusion = mission()
            self.assertEqual(fusion.config.rtk_hold_s, 2.0)
            car = Car(m, yaw_deg=40.0)
            car.run(1.0)
            c, s = math.cos(car.yaw), math.sin(car.yaw)
            fx, fy = m.nozzle or (0.0, 0.0)
            ox, oy = car.x + c * fx - s * fy, car.y + s * fx + c * fy
            route = dict(kind='path', points=[[ox + d * c, oy + d * s] for d in (6.0, 40.0)], closed=False, laps=1,
                         cruise=0.8)
            ok, msg = m.command({'cmd': 'route_start', 'route': route}, car.t)
            self.assertTrue(ok, msg)
            for _ in range(600):
                car.run(0.05)
                if m.phase == 'RUNNING' and car.v > 0.6:
                    break
            self.assertGreater(car.v, 0.6)
            feed = car.stream.feed
            car.stream.feed = lambda data, t: []             # 全站仪断点（失锁 / 蓝牙断）
            cut = car.t - rules.TS_LATENCY_S                 # 最后一个点的测量时刻附近
            car.run(1.5)
            self.assertGreater(car.v, 0.5)                   # 2 s 内推算接着走
            self.assertEqual(m.message, line_mission.TS_NOTICE_LOST_HOLD)
            paused_at = halted_at = None
            for _ in range(100):
                car.run(0.02)
                if paused_at is None and m.tracker.st.state == 'PAUSED':
                    paused_at = car.t                        # 下令停车（停喷、按减速度限制减到 0）
                if car.v < 1e-3:
                    halted_at = car.t
                    break
            self.assertIsNotNone(paused_at)
            self.assertLessEqual(paused_at - cut, 2.0 + 0.11)    # 满 2 s 下令停车（控制周期 50 ms + 点间隔 0.1 s）
            self.assertIsNotNone(halted_at)
            self.assertLess(halted_at - paused_at, 1.0)          # 0.8 m/s 以内按减速度限制 1 s 内停住
            job = (m.operations.status() or {}).get('job') or {}
            self.assertIs(job.get('painting'), False)            # 已停喷
            self.assertEqual(m.message, line_mission.TS_NOTICE_LOST)
            self.assertNotIn('卫星', m.message)
            car.stream.feed = feed                           # 点恢复
            for _ in range(400):
                car.run(0.05)
                if car.v > 0.3:
                    break
            self.assertGreater(car.v, 0.3)                   # 自动继续


class SelectedModeNotice(unittest.TestCase):
    """App 里切到全站仪模式时 user_rules.POSITION_SOURCE 还是 'gnss'：丢点提示照样按全站仪说。"""

    def test_selected_mode_wins_over_default(self):
        from test_total_station import mission
        m, _ = mission()
        self.assertEqual(rules.POSITION_SOURCE, 'gnss')
        self.assertFalse(m._total_station())
        m.position_source = 'total_station'
        self.assertTrue(m._total_station())


class JumpRejection(unittest.TestCase):
    """用户 12-02「给全站仪的 xy 做个滤波，不用被尖峰影响」：物理上不可能的跳变直接丢，不平均、不带延迟。"""

    def test_gate(self):
        g = ts.JumpGate(speed_mps=2.0, margin_m=0.05, slack_s=0.3)
        self.assertTrue(g.accept(10.0, 0.0, 0.0))
        self.assertTrue(g.accept(10.05, 0.08, 0.0))          # 1.6 m/s 正常走
        self.assertTrue(g.accept(10.05, 0.15, 0.0))          # 同一时刻收到的下一帧（蓝牙一次收好几帧）
        self.assertFalse(g.accept(10.10, 1.20, 0.0))         # 1 m 尖峰：丢
        self.assertTrue(g.accept(10.15, 0.23, 0.0))          # 接着的真点照用（和上一个用了的点比）
        self.assertFalse(g.accept(10.20, 0.23, -0.9))
        self.assertEqual(g.status()['rejected'], 2)
        self.assertEqual(g.status()['last_rejected_jump_m'], 0.9)
        self.assertTrue(g.accept(10.25, 5.0, 5.0, generation=7))   # 坐标系换了：重新开始
        # 上一个点本身是尖峰：允许的位移随时间变大，最多挡「尖峰 / 速度」秒
        g = ts.JumpGate(speed_mps=2.0, margin_m=0.05, slack_s=0.3)
        g.accept(0.0, 3.0, 0.0)                              # 第一个点就是 3 m 尖峰
        ok = [t for t in (0.05 * i for i in range(1, 40)) if g.accept(t, 0.0, 0.0)]
        self.assertLessEqual(ok[0], 3.0 / 2.0)

    def test_node_drops_spike(self):
        import total_station_node
        now = [100.0]
        n = total_station_node.TotalStationNode(clock=lambda: now[0], input_kind='ln160', wall=lambda: 5000.0)

        def site(t, e, nn):
            now[0] = t
            return n.on_site_point(NS(data=json.dumps({'t_mono': t, 'east': e, 'north': nn, 'z': 0.5,
                                                       'generation': 1})))
        self.assertEqual(site(100.0, 1.0, 1.0), 1)
        self.assertEqual(site(100.05, 1.04, 1.0), 1)
        self.assertEqual(site(100.10, 2.5, 1.0), 0)           # 1.5 m 跳：丢，不发 /gnss/raw
        self.assertEqual(site(100.15, 1.12, 1.0), 1)
        self.assertEqual(len(n.publishers_['/gnss/raw'].sent), 3)
        self.assertEqual(n.status()['total_station']['jumps']['rejected'], 1)
