#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LN-160 全站仪接成车的定位来源（2026-12-01，ts_station.py）：
已知几何下的换算（水平角顺 / 逆时针开关）、仪器即原点、A/B 控制点设站和 C 点检核、读数质量门槛（失锁 / 倾斜 / 整平 /
报错一个点都不出）、设站作废、存盘；ln160 节点 → /ln160/field → 全站仪定位节点的转发；开始作业前的检查；
App 遥测；延迟估计；全站仪模式全链路仿真（直线 + 圆，看喷头误差）。"""
import json
import math
import os
import random
import sys
import tempfile
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'radar_system'))
sys.path.insert(0, os.path.join(ROOT, 'radar_system', 'tools'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, ROOT)

import ros_stubs  # noqa: E402

ros_stubs.install()
sys.modules['sensor_msgs.msg'].Imu = ros_stubs._simple('Imu')

import gnss_fusion as gf  # noqa: E402
import line_node  # noqa: E402
import ln160  # noqa: E402
import ln160_node  # noqa: E402
import ts_station as tss  # noqa: E402
import user_rules as rules  # noqa: E402
from line_mission import LineMission  # noqa: E402
from test_single_antenna import gen5_configs  # noqa: E402

TURN = 2.0 * math.pi


# ---------------------------------------------------------------------------
# 造数据：场地真值 → 仪器读数（和被测代码反着算，自己写一遍）
# ---------------------------------------------------------------------------
class Truth:
    """仪器真实架在场地 (e0, n0, h0)，水平角 0 方向方位角 theta_deg（从北顺时针），水平角 clockwise 方向增大。"""

    def __init__(self, e0=5.3, n0=-7.1, h0=1.45, theta_deg=37.0, clockwise=True):
        self.e0, self.n0, self.h0 = e0, n0, h0
        self.theta = math.radians(theta_deg)
        self.clockwise = clockwise

    def polar(self, e, n, h):
        """场地点 → (斜距, 天顶角圈, 水平角圈)。"""
        de, dn = e - self.e0, n - self.n0
        s, c = math.sin(self.theta), math.cos(self.theta)
        x = de * s + dn * c                      # 沿水平角 0 方向
        y = -de * c + dn * s                     # 左
        z = h - self.h0
        hd = math.hypot(x, y)
        ha = math.atan2(-y, x) if self.clockwise else math.atan2(y, x)
        return math.sqrt(hd * hd + z * z), math.atan2(hd, z) / TURN, (ha / TURN) % 1.0

    def xyz(self, e, n, h):
        d, v, hz = self.polar(e, n, h)
        return tss.instrument_xyz(d, v, hz, self.clockwise)


def mfild(d, v, h, tracking=2, rotation=0, tilt=1, leveling=0, average=0, v_status=0, dist_text=None):
    """一帧 MFILD 解析结果（走 ln160.parse_mfild，质量判定用真的）。"""
    fields = [dist_text if dist_text is not None else '%.4f' % d, '%.8f' % v, '%.8f' % h,
              '0', str(tracking), str(rotation), str(tilt), str(leveling), str(average), str(v_status)]
    return ln160.parse_mfild(fields)


def mfild_frame(d, v, h, **kw):
    """带校验和的 MFILD 原文（同 test_ln160.frame），给 ln160 节点的收帧路径用。"""
    st = dict(tracking=2, rotation=0, tilt=1, leveling=0, average=0, v_status=0)
    st.update(kw)
    body = '@MFILD,%.4f,%.8f,%.8f,0,%d,%d,%d,%d,%d,%d,' % (
        d, v, h, st['tracking'], st['rotation'], st['tilt'], st['leveling'], st['average'], st['v_status'])
    b = body.encode('ascii')
    return b + ('%02X' % (sum(b) & 0xFF)).encode()


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def keeper(tmp=None, clock=None):
    path = os.path.join(tmp, 'station.json') if tmp else None
    return tss.StationKeeper(path, clock=clock or Clock(), wall=lambda: 1.7e9)


def capture(k, clock, truth, name, field, pole, n=25, noise=0.0, rng=None):
    """在已知地面点 field 上立 pole 高的棱镜杆，让 keeper 测 name 点。"""
    ok, msg = k.command(dict(op='station_point', name=name, east=field[0], north=field[1], height=field[2], pole_m=pole))
    assert ok, msg
    for _ in range(n):
        clock.t += 0.05
        e, nn, h = field[0], field[1], field[2] + pole
        if noise:
            e, nn, h = e + rng.gauss(0, noise), nn + rng.gauss(0, noise), h + rng.gauss(0, noise)
        k.on_mfild(mfild(*truth.polar(e, nn, h)), clock.t, 'L1')
    return k.result


A_FIELD = (10.0, 20.0, 0.12)
B_FIELD = (31.5, 4.0, -0.05)


def ab_station(tmp=None, truth=None, noise=0.0):
    clock = Clock()
    k = keeper(tmp, clock)
    k.on_link('L1')
    truth = truth or Truth()
    rng = random.Random(1)
    for name, f, pole in (('A', A_FIELD, 1.8), ('B', B_FIELD, 2.0)):
        r = capture(k, clock, truth, name, f, pole, noise=noise, rng=rng)
        assert r['ok'], r
    ok, msg = k.command(dict(op='station_solve'))
    assert ok, msg
    return k, clock, truth


# ---------------------------------------------------------------------------
class Conversion(unittest.TestCase):
    def test_known_geometry(self):
        """水平角 0 / 90° / 180°，天顶角 90°（水平）和 60°：x 沿 0 方向、y 左、z 上；顺时针 90° 在右边（y 负）。"""
        for clockwise, ninety_y in ((True, -10.0), (False, 10.0)):
            with self.subTest(clockwise=clockwise):
                x, y, z = tss.instrument_xyz(10.0, 0.25, 0.0, clockwise)
                self.assertAlmostEqual(x, 10.0)
                self.assertAlmostEqual(y, 0.0)
                self.assertAlmostEqual(z, 0.0)
                x, y, z = tss.instrument_xyz(10.0, 0.25, 0.25, clockwise)
                self.assertAlmostEqual(x, 0.0, places=9)
                self.assertAlmostEqual(y, ninety_y)
                x, y, z = tss.instrument_xyz(10.0, 0.25, 0.5, clockwise)
                self.assertAlmostEqual(x, -10.0)
                x, y, z = tss.instrument_xyz(10.0, 60.0 / 360.0, 0.0, clockwise)
                self.assertAlmostEqual(x, 10.0 * math.sin(math.radians(60)))
                self.assertAlmostEqual(z, 5.0)

    def test_one_switch_flips_everything(self):
        """user_rules.TS_HA_CLOCKWISE 一项：ln160.polar_to_local（/ln160/point、App）和定位换算一起变。"""
        for flag in (True, False):
            with mock.patch.object(rules, 'TS_HA_CLOCKWISE', flag):
                a = ln160.polar_to_local(20.0, 0.25, 0.1)
                b = tss.instrument_xyz(20.0, 0.25, 0.1)
                self.assertEqual(a, b)
                self.assertEqual(a[1] < 0, flag)

    def test_origin_station(self):
        """仪器即原点：水平角 0 方向当北，顺时针 90° 是东。"""
        st = tss.origin_station()
        e, n, h = tss.locate(st, *tss.instrument_xyz(10.0, 0.25, 0.0, True))
        self.assertAlmostEqual(e, 0.0, places=9)
        self.assertAlmostEqual(n, 10.0)
        e, n, h = tss.locate(st, *tss.instrument_xyz(10.0, 0.25, 0.25, True))
        self.assertAlmostEqual(e, 10.0)
        self.assertAlmostEqual(n, 0.0, places=9)
        self.assertAlmostEqual(tss.locate(st, 1.0, 2.0, 0.3)[2], 0.3)

    def test_locate_round_trip_random(self):
        rng = random.Random(7)
        for _ in range(100):
            for cw in (True, False):
                t = Truth(rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(-2, 2), rng.uniform(0, 360), cw)
                st = dict(e0=t.e0, n0=t.n0, h0=t.h0, theta=t.theta)
                p = (rng.uniform(-100, 100), rng.uniform(-100, 100), rng.uniform(-1, 3))
                got = tss.locate(st, *t.xyz(*p))
                for a, b in zip(got, p):
                    self.assertAlmostEqual(a, b, delta=1e-9)


class Resection(unittest.TestCase):
    def test_ab_recovers_the_station(self):
        rng = random.Random(3)
        for _ in range(50):
            cw = rng.random() < 0.5
            t = Truth(rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(-1, 2), rng.uniform(-180, 180), cw)
            pa, pb = rng.uniform(1, 2.5), rng.uniform(1, 2.5)
            a = (rng.uniform(-60, 60), rng.uniform(-60, 60), rng.uniform(-0.5, 0.5))
            b = (a[0] + rng.uniform(5, 40), a[1] + rng.uniform(-40, 40), rng.uniform(-0.5, 0.5))
            st, check = tss.resect_ab(a, b, t.xyz(a[0], a[1], a[2] + pa), t.xyz(b[0], b[1], b[2] + pb), pa, pb)
            self.assertAlmostEqual(st['e0'], t.e0, delta=1e-7)
            self.assertAlmostEqual(st['n0'], t.n0, delta=1e-7)
            self.assertAlmostEqual(st['h0'], t.h0, delta=1e-7)
            self.assertAlmostEqual(math.cos(st['theta'] - t.theta), 1.0, places=12)
            self.assertLess(abs(check['ab_error_mm']), 1e-3)
            # 换了站之后同一个场地点算出来还是它（仪器换位置重新架设，场地坐标不变）
            p = (rng.uniform(-50, 50), rng.uniform(-50, 50), 1.0)
            for x, y in zip(tss.locate(st, *t.xyz(*p)), p):
                self.assertAlmostEqual(x, y, delta=1e-6)

    def test_ab_checks(self):
        t = Truth()
        ma = t.xyz(A_FIELD[0], A_FIELD[1], A_FIELD[2] + 1.8)
        mb = t.xyz(B_FIELD[0], B_FIELD[1], B_FIELD[2] + 2.0)
        with self.assertRaisesRegex(ValueError, '间距对不上'):
            tss.resect_ab(A_FIELD, (B_FIELD[0] + 0.05, B_FIELD[1], B_FIELD[2]), ma, mb, 1.8, 2.0)
        with self.assertRaisesRegex(ValueError, '仪器高差'):
            tss.resect_ab(A_FIELD, B_FIELD, ma, mb, 1.8, 2.1)            # 杆高报错 10 cm
        with self.assertRaisesRegex(ValueError, '太近'):
            tss.resect_ab(A_FIELD, (A_FIELD[0] + 1.0, A_FIELD[1], 0.0), ma, ma, 1.8, 1.8)

    def test_wrong_direction_switch_is_caught_by_c_check(self):
        """水平角方向设反了：A/B 照样能「设站」（镜像），但第三个点 C 对不上——C 点检核就是用来抓这种错的。"""
        t = Truth(clockwise=False)                                      # 真机逆时针
        k = keeper()
        clock = k.clock
        k.on_link('L1')
        rng = random.Random(1)
        with mock.patch.object(rules, 'TS_HA_CLOCKWISE', True):         # 车上按顺时针算
            for name, f, pole in (('A', A_FIELD, 1.8), ('B', B_FIELD, 2.0)):
                self.assertTrue(capture(k, clock, t, name, f, pole, rng=rng)['ok'])
            self.assertTrue(k.command(dict(op='station_solve'))[0])
            c_field = (12.0, -3.0, 0.0)
            capture(k, clock, t, 'C', c_field, 1.5, rng=rng)
            ok, msg = k.command(dict(op='station_check'))
        self.assertFalse(ok)
        self.assertIn('不通过', msg)


class Keeper(unittest.TestCase):
    def test_no_station_no_point(self):
        k = keeper()
        k.on_link('L1')
        self.assertIsNone(k.on_mfild(mfild(10.0, 0.25, 0.1), 1.0, 'L1'))
        self.assertEqual(k.status()['reason'], '还没设站')

    def test_origin_then_points(self):
        k = keeper()
        self.assertFalse(k.command(dict(op='station_origin'))[0])       # 没连上不能设站
        k.on_link('L1')
        self.assertTrue(k.command(dict(op='station_origin'))[0])
        p = k.on_mfild(mfild(10.0, 0.25, 0.25), 5.0, 'L1')
        self.assertAlmostEqual(p['east'], 10.0)
        self.assertAlmostEqual(p['north'], 0.0, places=6)
        self.assertEqual((p['t'], p['quality'], p['method']), (5.0, 'valid', 'origin'))
        st = k.status()
        self.assertTrue(st['valid'])
        self.assertEqual(st['method_text'], '仪器即原点')

    def test_quality_gate_no_point_and_no_hold(self):
        """只有 valid / averaging 出点；失锁、未跟踪、转动、倾斜、整平、竖直角、报错、等距离刷新都不出，也不沿用上一点。"""
        k = keeper()
        with mock.patch.object(rules, 'TS_STATION_INVALIDATE', ()):     # 这里只看门槛，不让设站作废
            k.on_link('L1')
            k.command(dict(op='station_origin'))
            good = (12.0, 0.25, 0.1)
            self.assertIsNotNone(k.on_mfild(mfild(*good), 1.0, 'L1'))
            self.assertIsNotNone(k.on_mfild(mfild(*good, average=1), 1.05, 'L1'))   # 平均中能用
            bad = dict(tracking_lost=dict(tracking=3), not_tracking=dict(tracking=0),
                       rotating=dict(tracking=0, rotation=1), tilt=dict(tilt=0), leveling=dict(leveling=1),
                       angle_range=dict(v_status=1), waiting_distance=dict(dist_text='E297'),
                       error=dict(dist_text='E200'), out_of_range=dict())
            for q, kw in bad.items():
                with self.subTest(q):
                    args = (200.0, 0.25, 0.1) if q == 'out_of_range' else good
                    d = mfild(*args, **kw)
                    self.assertEqual(d['quality'], q)
                    self.assertIsNone(k.on_mfild(d, 1.1, 'L1'))
            self.assertIsNotNone(k.on_mfild(mfild(*good), 1.2, 'L1'))

    def test_invalidation_rules(self):
        for why, frame in (('leveling', dict(leveling=1)), ('tilt', dict(tilt=0))):
            with self.subTest(why):
                k = keeper()
                k.on_link('L1')
                k.command(dict(op='station_origin'))
                k.on_mfild(mfild(10.0, 0.25, 0.1, **frame), 1.0, 'L1')
                self.assertFalse(k.valid)
                self.assertEqual(k.status()['reason'], tss.INVALIDATE_TEXT[why])
                self.assertIsNone(k.on_mfild(mfild(10.0, 0.25, 0.1), 1.1, 'L1'))   # 好了也不出点：要重新设站
        k = keeper()
        k.on_link('L1')
        k.command(dict(op='station_origin'))
        k.on_link(None)                                                  # 断开
        self.assertTrue(k.valid)                                         # 断开本身不作废……
        k.on_link('L2')                                                  # ……换了一条连接才作废
        self.assertFalse(k.valid)
        self.assertIn('连接断过', k.status()['reason'])
        with mock.patch.object(rules, 'TS_STATION_INVALIDATE', ()):
            k = keeper()
            k.on_link('L1')
            k.command(dict(op='station_origin'))
            k.on_link('L2')
            self.assertTrue(k.valid)                                     # 规则关掉就不作废

    def test_ab_through_keeper_and_save_load(self):
        with tempfile.TemporaryDirectory() as tmp:
            k, clock, truth = ab_station(tmp, noise=0.0005)
            st = k.status()
            self.assertTrue(st['valid'])
            self.assertEqual(st['method'], 'ab')
            self.assertAlmostEqual(st['e0'], truth.e0, delta=0.002)
            self.assertAlmostEqual(st['n0'], truth.n0, delta=0.002)
            p = (15.0, 8.0, 1.0)
            out = k.on_mfild(mfild(*truth.polar(*p)), clock.t, 'L1')
            self.assertLess(math.hypot(out['east'] - p[0], out['north'] - p[1]), 0.003)
            # C 点检核
            r = capture(k, clock, truth, 'C', (12.0, -3.0, 0.0), 1.5)
            self.assertTrue(r['ok'])
            ok, msg = k.command(dict(op='station_check'))
            self.assertTrue(ok, msg)
            # 存盘：节点重启读回来（按 'reconnect' 规则作废，原因如实写；A/B 已知坐标留着）
            k2 = keeper(tmp)
            st2 = k2.status()
            self.assertFalse(st2['valid'])
            self.assertEqual(st2['method'], 'ab')
            self.assertIn('连接断过', st2['reason'])
            self.assertEqual(st2['points']['A']['field'], list(A_FIELD))
            self.assertFalse(st2['points']['A']['this_link'])
            k2.on_link('L9')
            self.assertFalse(k2.command(dict(op='station_solve'))[0])     # 上次连接测的 A/B 不能直接用

    def test_capture_failures(self):
        clock = Clock()
        k = keeper(clock=clock)
        k.on_link('L1')
        t = Truth()
        k.command(dict(op='station_point', name='A', east=1.0, north=2.0, height=0.0, pole_m=1.8))
        clock.t += 0.05
        k.on_mfild(mfild(*t.polar(1.0, 2.0, 1.8), tracking=3), clock.t, 'L1')       # 失锁
        self.assertFalse(k.result['ok'])
        self.assertIn('读数不可用', k.result['message'])
        k.command(dict(op='station_point', name='A', east=1.0, north=2.0, height=0.0, pole_m=1.8))
        rng = random.Random(2)
        for _ in range(25):
            clock.t += 0.05
            k.on_mfild(mfild(*t.polar(1.0 + rng.uniform(-.01, .01), 2.0, 1.8)), clock.t, 'L1')   # 杆在晃
        self.assertFalse(k.result['ok'])
        self.assertIn('在跳', k.result['message'])
        k.command(dict(op='station_point', name='A', east=1.0, north=2.0, height=0.0, pole_m=1.8))
        clock.t += 5.0
        k.tick()                                                         # 没数据：超时给结果
        self.assertFalse(k.result['ok'])
        self.assertIsNone(k.capture)
        for bad in (dict(name='D'), dict(name='A', east='x'), dict(name='A', pole_m=9)):
            cmd = dict(op='station_point', east=1.0, north=2.0, height=0.0, pole_m=1.0)
            cmd.update(bad)
            self.assertFalse(k.command(cmd)[0])
        self.assertFalse(k.command(dict(op='station_solve'))[0])
        self.assertFalse(k.command(dict(op='station_nope'))[0])
        self.assertTrue(k.command(dict(op='station_clear'))[0])


# ---------------------------------------------------------------------------
class Forwarding(unittest.TestCase):
    def test_ln160_frames_to_field_points(self):
        """ln160 节点收帧路径：每帧都有 /ln160/raw；有效读数有仪器坐标点；设站有效才有场地点。"""
        k, clock, truth = ab_station()
        p = (14.0, 6.0, 1.1)
        good = mfild_frame(*truth.polar(*p))
        lost = mfild_frame(*truth.polar(*p), tracking=3)
        ack = b'@MFILD,\x06,'
        out = ln160_node.handle_frames(None, k, [(1.7e9, 200.0, 'L1', good), (1.7e9, 200.05, 'L1', lost),
                                                 (1.7e9, 200.1, 'L1', ack)])
        self.assertEqual(len(out), 3)
        raw, point, field = out[0]
        self.assertTrue(raw.startswith('1700000000.000,@MFILD,'))
        self.assertIsNotNone(point)
        self.assertEqual(field['t'], 200.0)
        self.assertAlmostEqual(field['east'], p[0], delta=1e-3)
        self.assertAlmostEqual(field['north'], p[1], delta=1e-3)
        self.assertEqual(out[1][1:], (None, None))                       # 失锁：没有点
        self.assertEqual(out[2][1:], (None, None))

    def _node(self, clock):
        import total_station_node
        return total_station_node.TotalStationNode(clock=clock, start=False, input_mode='ln160')

    def test_total_station_node_ln160_mode(self):
        clock = Clock(50.0)
        node = self._node(clock)
        self.assertIsNone(node.link)                                     # 不开蓝牙
        pt = dict(t=50.0, east=3.0, north=4.0, height=1.0, quality='valid', method='ab')
        self.assertEqual(node.handle_field(pt, 50.02), 1)
        m = json.loads(node.publishers_['/gnss/raw'].sent[-1].data)
        self.assertAlmostEqual(m['t'], 50.0 - rules.TS_LATENCY_S)
        self.assertEqual(m['total_station']['east'], 3.0)
        fusion = gf.GnssFusion()
        fusion.set_origin(rules.TS_ORIGIN_LAT, rules.TS_ORIGIN_LON, rules.TS_ORIGIN_HEIGHT_M)
        e, n = fusion.to_local(m['lat'], m['lon'])
        self.assertAlmostEqual(e, 3.0, delta=1e-4)
        self.assertAlmostEqual(n, 4.0, delta=1e-4)
        # 这里再把一道关：质量、设站、旧点、坏数据都不发
        for bad, why in ((dict(pt, quality='tracking_lost'), 'quality'), (dict(pt, method=None), 'station'),
                         (dict(pt, t=49.0), 'stale'), (dict(pt, east='x'), 'bad'), (None, 'bad')):
            self.assertEqual(node.handle_field(bad, 50.02), 0)
        self.assertEqual(node.dropped, dict(quality=1, station=1, stale=1, bad=2))
        self.assertEqual(len(node.publishers_['/gnss/raw'].sent), 1)

    def test_status_is_truthful(self):
        clock = Clock(50.0)
        node = self._node(clock)
        st = node.status(50.0)
        ts = st['total_station']
        self.assertEqual((ts['input'], ts['connected'], ts['locked']), ('ln160', False, False))
        self.assertIsNone(st['sats'])                                    # 全站仪没有卫星数，不填 0 冒充
        node.ln160 = (50.0, dict(state='connected', hz=20.0,
                                 mfild=dict(age_s=0.05, tracking=2, quality='valid', quality_text='有效'),
                                 station=dict(valid=True, method='ab', method_text='A/B 控制点设站', reason=None)))
        node.handle_field(dict(t=50.0, east=1.0, north=1.0, height=0.0, quality='valid', method='ab'), 50.0)
        ts = node.status(50.1)['total_station']
        self.assertTrue(ts['connected'] and ts['locked'])
        self.assertEqual(ts['ln160_hz'], 20.0)
        self.assertTrue(ts['station']['valid'])
        self.assertIsNone(tss.start_block_reason(ts, 0.1))
        node.ln160[1]['mfild'] = dict(age_s=0.05, tracking=3, quality='tracking_lost', quality_text='棱镜失锁')
        ts = node.status(50.1)['total_station']
        self.assertFalse(ts['locked'])
        self.assertIn('棱镜失锁', tss.start_block_reason(ts, 0.1))
        ts = node.status(53.0)['total_station']                          # ln160 节点 3 s 没状态
        self.assertFalse(ts['connected'])


class StartCheck(unittest.TestCase):
    OK = dict(input='ln160', connected=True, locked=True, lock_text='有效', age_s=0.1,
              station=dict(valid=True, method='ab'))

    def test_reasons(self):
        self.assertIsNone(tss.start_block_reason(self.OK, 0.2))
        cases = ((None, 0.2, '没在发状态'), (self.OK, 3.0, '没在发状态'), (self.OK, None, '没在发状态'),
                 (dict(self.OK, connected=False), 0.2, '没连上'),
                 (dict(self.OK, station=dict(valid=False, reason='全站仪重新整平了')), 0.2, '没设站（全站仪重新整平了）'),
                 (dict(self.OK, station={}), 0.2, '没设站'),
                 (dict(self.OK, locked=False, lock_text='棱镜失锁'), 0.2, '没锁定棱镜（棱镜失锁）'),
                 (dict(self.OK, age_s=2.5), 0.2, '超过 2 s 没更新'), (dict(self.OK, age_s=None), 0.2, '超过 2 s 没更新'))
        for ts, age, text in cases:
            with self.subTest(text):
                self.assertIn(text, tss.start_block_reason(ts, age))
        # 文本行输入没有设站、锁定这些概念，只看数据新不新
        self.assertIsNone(tss.start_block_reason(dict(input='text', age_s=0.3), 0.2))

    def test_line_node_blocks_start_commands(self):
        fake = mock.Mock()
        fake.clock = lambda: 10.0
        fake._ts_status = None
        with mock.patch.object(rules, 'POSITION_SOURCE', 'total_station'):
            self.assertIn('没在发状态', line_node.LineNode.ts_start_block(fake, 10.0))
            fake._ts_status = (9.8, self.OK)
            self.assertIsNone(line_node.LineNode.ts_start_block(fake, 10.0))
            fake._ts_status = (9.8, dict(self.OK, station=dict(valid=False, reason='还没设站')))
            self.assertIn('没设站', line_node.LineNode.ts_start_block(fake, 10.0))
            fake._ts_status = (6.0, self.OK)
            self.assertIn('没在发状态', line_node.LineNode.ts_start_block(fake, 10.0))
        with mock.patch.object(rules, 'POSITION_SOURCE', 'gnss'):
            self.assertIsNone(line_node.LineNode.ts_start_block(fake, 10.0))   # 卫星模式不管
        for cmd in ('route_start', 'route_start_current', 'route_field_start', 'route_resume', 'route_orient'):
            self.assertIn(cmd, line_node.TS_START_COMMANDS)
        self.assertNotIn('stop', line_node.TS_START_COMMANDS)
        self.assertNotIn('route_pause', line_node.TS_START_COMMANDS)

    def test_app_telemetry(self):
        import app_link
        g = dict(_rx_monotonic=10.0, source='total_station', rtk='FIXED', sats=None, total_station=dict(
            self.OK, rate_hz=19.8, ln160_hz=20.0, station=dict(valid=False, method='ab', reason='全站仪重新整平了')))
        out = app_link.rtk_telemetry(g, 10.5)
        self.assertEqual(out['position_source'], 'total_station')
        ts = out['total_station']
        self.assertEqual((ts['locked'], ts['rate_hz'], ts['instrument_hz']), (True, 19.8, 20.0))
        self.assertFalse(ts['station']['valid'])
        self.assertIn('没设站', ts['start_block'])
        self.assertIsNone(out['sats'])
        self.assertEqual(app_link.rtk_telemetry(dict(_rx_monotonic=10.0, rtk='FIXED'), 10.5)['position_source'], 'gnss')


    def test_app_station_commands_are_forwarded(self):
        import app_link
        cmd = app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'station_point', 'id': 'p1', 'name': 'A',
                                                 'east': 10, 'north': 20.5, 'height': 0.1, 'pole_m': 1.8}))
        self.assertEqual(cmd, {'type': 'ln160', 'id': 'p1', 'op': 'station_point', 'name': 'A', 'east': 10.0,
                               'north': 20.5, 'height': 0.1, 'pole_m': 1.8})
        for op in ('station_origin', 'station_solve', 'station_check', 'station_clear'):
            self.assertEqual(app_link.parse_command(json.dumps({'type': 'ln160', 'op': op}))['op'], op)
        for bad in (dict(name='D'), dict(east='1'), dict(pole_m=None)):
            msg = dict(type='ln160', op='station_point', name='A', east=1, north=2, height=0, pole_m=1.5)
            msg.update(bad)
            with self.assertRaises(app_link.CommandError):
                app_link.parse_command(json.dumps(msg))
        out = app_link.ln160_telemetry(dict(_rx_monotonic=1.0, state='connected', station=dict(valid=True)), 1.5)
        self.assertEqual(out['station'], dict(valid=True))


class Latency(unittest.TestCase):
    def _drive(self, latency, profile):
        """直线：先加速、匀速、再减速；全站仪 20 Hz、收到时刻 = 测量时刻 + latency；轮速 50 Hz，2% 比例误差。"""
        rng = random.Random(4)
        heading = math.radians(25)
        ts, wh = [], []
        s, t, dt = 0.0, 0.0, 0.01
        hist = []
        while t < 14.0:
            v = profile(t)
            s += v * dt
            t = round(t + dt, 4)
            hist.append((t, s))
            if round(t * 100) % 2 == 0:
                wh.append((t, v * 1.02))
            if round(t * 100) % 5 == 0:
                ts.append((t + latency, 3.0 + s * math.cos(heading) + rng.gauss(0, .001),
                           -2.0 + s * math.sin(heading) + rng.gauss(0, .001)))
        return ts, wh

    def test_recovers_latency_with_speed_changes(self):
        import ts_latency

        def profile(t):
            return min(1.0, t / 2.0) if t < 10 else max(0.0, 1.0 - (t - 10) / 2.0)
        for lat in (0.06, 0.12, 0.2):
            with self.subTest(lat=lat):
                r = ts_latency.estimate_latency(*self._drive(lat, profile))
                self.assertAlmostEqual(r['latency_s'], lat, delta=0.01)
                self.assertAlmostEqual(r['scale'], 1 / 1.02, delta=0.003)

    def test_constant_speed_is_refused(self):
        import ts_latency
        with self.assertRaisesRegex(ValueError, '匀速'):
            ts_latency.estimate_latency(*self._drive(0.1, lambda t: 1.0))


# ---------------------------------------------------------------------------
# 全链路仿真：仪器读数 → ln160 节点（设站、出场地点）→ 全站仪定位节点（定位消息）→ 融合 → 任务层控制 → 差速车
# ---------------------------------------------------------------------------
class DiffCar:
    """差速车运动学真值；棱镜在喷头正上方（TS_PRISM_XY，高 TS_PRISM_HEIGHT_M）。
    全站仪 20 Hz，测角 1″、测距 2 mm 噪声，晚 TS_LATENCY_S 收到；数据走真的 ln160_node.handle_frames、
    StationKeeper、TotalStationNode.handle_field。"""

    def __init__(self, mission, keeper, node, truth, x, y, yaw_deg):
        self.m, self.k, self.node, self.truth = mission, keeper, node, truth
        self.x, self.y, self.yaw = x, y, math.radians(yaw_deg)
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.t, self.motion = 300.0, 'IDLE'
        self.imu_yaw = 0.4
        self.rng = random.Random(11)
        self.hist = []
        self.err = []          # (喷着没, 融合喷头 − 真喷头 m, 真喷头)

    def nozzle(self, x, y, yaw):
        ax, ay = rules.TS_PRISM_XY
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * ax - s * ay, y + s * ax + c * ay

    def prism_at(self, t):
        x, y, yaw = next(((a, b, c) for (s, a, b, c) in reversed(self.hist) if s <= t + 1e-9),
                         (self.x, self.y, self.yaw))
        return self.nozzle(x, y, yaw)

    def sense(self):
        self.m.on_imu(self.t, self.w, self.imu_yaw + self.yaw, roll=0.0, pitch=0.0)
        self.m.on_wheel(self.t, self.v, self.w)
        if round(self.t * 1000) % 50 == 0:
            e, n = self.prism_at(self.t - rules.TS_LATENCY_S)
            d, v, h = self.truth.polar(e, n, rules.TS_PRISM_HEIGHT_M)
            ang = math.radians(1.0 / 3600.0) / TURN
            d += self.rng.gauss(0, 0.002)
            v += self.rng.gauss(0, ang)
            h = (h + self.rng.gauss(0, ang)) % 1.0
            for _raw, _pt, field in ln160_node.handle_frames(None, self.k, [(1.7e9, self.t, 'L1',
                                                                              mfild_frame(d, v, h))]):
                if field is not None:
                    self.node.handle_field(json.loads(json.dumps(field)), self.t)
            sent = self.node.publishers_['/gnss/raw'].sent
            while sent:
                self.m.on_gnss(json.loads(sent.pop(0).data))

    def run(self, seconds, dt=0.02):
        for _ in range(int(round(seconds / dt))):
            self.t = round(self.t + dt, 3)
            self.sense()
            if round(self.t * 1000) % 20 == 0:
                vx, wz, select = self.m.tick(self.t, self.motion)
                if select is True:
                    self.motion = 'NAVIGATION'
                elif select is False:
                    self.motion = 'IDLE'
                self.cmd = (vx, wz) if self.motion == 'NAVIGATION' else (0.0, 0.0)
                pose = self.m.fusion.pose(self.t)
                if self.m.phase == 'RUNNING' and getattr(pose, 'usable_for_control', False):
                    est = self.nozzle(pose.x, pose.y, pose.yaw)
                    true = self.nozzle(self.x, self.y, self.yaw)
                    self.err.append((bool(self.m.pump_on), math.hypot(est[0] - true[0], est[1] - true[1]), true))
            self.hist.append((self.t, self.x, self.y, self.yaw))     # t 时刻的真值（先记再走，别错一拍）
            del self.hist[:-400]
            tv, tw = self.cmd
            self.v += max(-1.0 * dt, min(1.0 * dt, tv - self.v))
            self.w += max(-3.0 * dt, min(3.0 * dt, tw - self.w))
            self.yaw += self.w * dt
            self.x += self.v * dt * math.cos(self.yaw)
            self.y += self.v * dt * math.sin(self.yaw)


class FullChainSim(unittest.TestCase):
    """全站仪模式全链路跑一条直线、一个圆（圆弧），看喷头误差：
    - 定位误差：融合推出的喷头 − 真喷头（全站仪 + 设站 + 延迟补偿 + 融合，不含控制）；
    - 画线误差：真喷头离图纸线多远（含控制）。"""

    def setup_chain(self, truth):
        k, clock, _ = ab_station(truth=truth, noise=0.0005)
        import total_station_node
        node = total_station_node.TotalStationNode(clock=lambda: 0.0, start=False, input_mode='ln160')
        dual, _ = gen5_configs()
        cfg = line_node.total_station_config(dual)
        fusion = gf.GnssFusion(cfg)
        fusion.set_origin(rules.TS_ORIGIN_LAT, rules.TS_ORIGIN_LON, rules.TS_ORIGIN_HEIGHT_M)
        return LineMission(fusion, gf, single_config=cfg), k, node

    def drive(self, car, route):
        car.run(1.0)
        ok, msg = car.m.command({'cmd': 'route_start', 'route': route}, car.t)
        self.assertTrue(ok, msg)
        for _ in range(1200):
            car.run(0.1)
            if car.m.phase in ('IDLE', 'DONE') and car.err:
                break
        painted = [e for e in car.err if e[0]]
        self.assertGreater(len(painted), 50, car.m.message)
        return painted

    def test_straight_line(self):
        truth = Truth(e0=-4.0, n0=-6.0, h0=1.5, theta_deg=-58.0)
        m, k, node = self.setup_chain(truth)
        car = DiffCar(m, k, node, truth, x=2.0, y=1.0, yaw_deg=20.0)
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        fx, fy = car.nozzle(car.x, car.y, car.yaw)
        a = (fx + 3.0 * c, fy + 3.0 * s)
        b = (fx + 15.0 * c, fy + 15.0 * s)
        painted = self.drive(car, dict(kind='path', points=[list(a), list(b)], closed=False, laps=1, cruise=0.8))
        est = max(e for _, e, _ in painted)
        ux, uy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ux, uy)
        cross = [abs((p[0] - a[0]) * uy - (p[1] - a[1]) * ux) / L for _, _, p in painted]
        cross_mid = sorted(cross)[int(0.95 * len(cross))]
        print('\n[全站仪仿真·直线 12 m] 定位误差（喷头）最大 %.1f mm；画线横向误差 95%% %.1f mm、最大 %.1f mm'
              % (est * 1000, cross_mid * 1000, max(cross) * 1000))
        self.assertLess(est, 0.008)
        self.assertLess(cross_mid, 0.020)

    def test_circle(self):
        truth = Truth(e0=9.0, n0=-12.0, h0=1.4, theta_deg=140.0)
        m, k, node = self.setup_chain(truth)
        car = DiffCar(m, k, node, truth, x=1.0, y=-3.5, yaw_deg=0.0)
        center, r = (2.0, 0.0), 3.0
        painted = self.drive(car, dict(kind='circle', center=list(center), radius=r, clockwise=False, laps=1,
                                       cruise=0.6))
        est = max(e for _, e, _ in painted)
        radial = [abs(math.hypot(p[0] - center[0], p[1] - center[1]) - r) for _, _, p in painted]
        r95 = sorted(radial)[int(0.95 * len(radial))]
        print('\n[全站仪仿真·圆 r=3 m] 定位误差（喷头）最大 %.1f mm；画线径向误差 95%% %.1f mm、最大 %.1f mm'
              % (est * 1000, r95 * 1000, max(radial) * 1000))
        self.assertLess(est, 0.008)
        self.assertLess(r95, 0.030)


if __name__ == '__main__':
    unittest.main()
