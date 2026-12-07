#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全站仪定位（user_rules.POSITION_SOURCE = 'total_station'，2026-11-29 用户「不用卫星，用全站仪，棱镜在喷嘴的上方」）：
一行 xyz 怎么认、坐标轴、延迟、换成融合用的定位消息（全站仪坐标就是车的本地坐标），融合按棱镜杠杆臂、棱镜高做倾斜补偿，
任务层照单天线那套定车头、开始作业；rtk 服务入口改跑全站仪节点。"""
import json
import math
import os
import random
import sys
import unittest
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'radar_system'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, ROOT)

import ros_stubs  # noqa: E402

ros_stubs.install()
sys.modules['sensor_msgs.msg'].Imu = ros_stubs._simple('Imu')

import gnss_fusion as gf  # noqa: E402
import line_node  # noqa: E402
import total_station as ts  # noqa: E402
import user_rules as rules  # noqa: E402
from line_mission import LineMission  # noqa: E402
from position_mode import STATION_NO_IMU, Selection  # noqa: E402
from test_single_antenna import gen5_configs  # noqa: E402


class Parse(unittest.TestCase):
    def test_plain_and_tagged_lines(self):
        for line, want in (('123.456,789.012,1.234', (123.456, 789.012, 1.234)),
                           ('  123.456 789.012  1.234\r', (123.456, 789.012, 1.234)),
                           ('N=123.456 E=789.012 Z=1.234', (123.456, 789.012, 1.234)),
                           ('$XYZ,-12.5,7.25,0.5*4F', (-12.5, 7.25, 0.5)),
                           ('PT12;100.0;200.0;3.0;m', (100.0, 200.0, 3.0)),
                           (b'1e2\t2e2\t-3', (100.0, 200.0, -3.0))):
            with self.subTest(line=line):
                self.assertEqual(ts.parse_point(line), want)

    def test_junk_is_not_a_point(self):
        for line in ('', 'ERROR 1283', '12.0,13.0', 'nan,1,2', '1,2,inf', '5e7,1,1', '$GPGGA,,,,'):
            with self.subTest(line=line):
                self.assertIsNone(ts.parse_point(line))

    def test_skip_leading_numbers(self):
        self.assertEqual(ts.parse_point('17 100.0 200.0 3.0', skip=1), (100.0, 200.0, 3.0))   # 行首点号

    def test_axes(self):
        self.assertEqual(ts.east_north(10.0, 20.0, 'NE'), (20.0, 10.0))      # 测量习惯：X 北、Y 东
        self.assertEqual(ts.east_north(10.0, 20.0, 'EN'), (10.0, 20.0))
        with self.assertRaises(ValueError):
            ts.TsConfig(axes='XY')

    def test_rules(self):
        self.assertEqual(rules.POSITION_SOURCE, 'gnss')                         # 默认还是卫星
        self.assertGreaterEqual(rules.TS_SATS_EQUIV, rules.SATS_FULL)
        self.assertLessEqual(rules.TS_SIGMA_M, rules.RTK_ACCEPT_SIGMA_M)


class Stream(unittest.TestCase):
    def test_lines_split_across_reads_and_latency(self):
        s = ts.TotalStationStream(ts.TsConfig(latency_s=0.1))
        self.assertEqual(s.feed(b'10.000,20.0', 5.0), [])
        out = s.feed(b'00,1.5\r\n11.0,21.0,1.5\nbad line\n', 5.2)
        self.assertEqual(len(out), 2)
        self.assertEqual(s.bad_lines, 1)
        m = out[0]
        self.assertAlmostEqual(m['t'], 5.1)
        self.assertEqual(m['t_rx'], 5.2)
        self.assertEqual((m['kind'], m['source'], m['antenna_mode'], m['sol'], m['pdop_ok']),
                         ('fix', 'TOTAL_STATION', 'single', 'NARROW_INT', True))
        self.assertGreaterEqual(m['sats'], rules.SATS_MIN)
        self.assertEqual((m['total_station']['east'], m['total_station']['north']), (20.0, 10.0))   # 'NE'
        self.assertEqual(s.status(5.2)['points'], 2)

    def test_long_junk_without_newline_is_dropped(self):
        s = ts.TotalStationStream()
        s.feed(b'x' * (ts.MAX_LINE + 10), 1.0)
        self.assertEqual(s.feed(b'1,2,3\n', 1.1)[0]['total_station']['east'], 2.0)

    def test_local_coordinates_are_the_total_station_coordinates(self):
        """融合原点 = 全站仪 (0, 0)：消息里的经纬度换回本地正好是全站仪的东、北（1 km 内差不到 0.1 mm）。"""
        cfg = ts.TsConfig()
        s = ts.TotalStationStream(cfg)
        fusion = gf.GnssFusion()
        fusion.set_origin(cfg.origin_lat, cfg.origin_lon, cfg.origin_height_m)
        rng = random.Random(3)
        for _ in range(50):
            a, b = rng.uniform(-1000, 1000), rng.uniform(-1000, 1000)
            m = s.message(a, b, 1.2, 0.0)
            e, n = fusion.to_local(m['lat'], m['lon'])
            self.assertAlmostEqual(e, b, delta=1e-4)
            self.assertAlmostEqual(n, a, delta=1e-4)


class Car:
    """直线车（同 test_single_antenna.Car）：棱镜在喷头正上方（user_rules.TS_PRISM_XY、高 TS_PRISM_HEIGHT_M），
    全站仪 10 Hz、1 mm 抖动、晚 TS_LATENCY_S 收到，按「北,东,高」一行发；车身横滚 roll_deg（左侧抬起为正）。"""

    def __init__(self, mission, yaw_deg=30.0, x=12.0, y=-5.0, roll_deg=0.0, use_imu=True):
        self.m = mission
        self.use_imu = use_imu
        self.stream = ts.TotalStationStream()
        self.x, self.y, self.v, self.odo = x, y, 0.0, 0.0     # 后轴中心，全站仪坐标的东、北
        self.yaw = math.radians(yaw_deg)
        self.roll = math.radians(roll_deg)
        self.imu_yaw = 0.77
        self.t, self.motion = 100.0, 'IDLE'
        self.rng = random.Random(5)
        self.selects = []
        self.hist = []
        self.cmd = 0.0

    def prism(self, t):
        """t 时刻棱镜中心的水平位置：杠杆臂 + 棱镜高 × 横滚（左侧抬起，杆往右倒）。"""
        x, y, yaw = next(((a, b, c) for (s, a, b, c) in reversed(self.hist) if s <= t + 1e-9),
                         (self.x, self.y, self.yaw))
        ax, ay = rules.TS_PRISM_XY
        ay -= rules.TS_PRISM_HEIGHT_M * math.sin(self.roll)
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * ax - s * ay, y + s * ax + c * ay

    def sense(self, turn_rate=0.0, *, wheel=True):
        if self.use_imu:
            self.m.on_imu(self.t, turn_rate, self.imu_yaw, roll=self.roll, pitch=0.0)
        if wheel:
            self.m.on_wheel(self.t, self.v, turn_rate)
        if round(self.t * 1000) % 100 == 0:
            e, n = self.prism(self.t - rules.TS_LATENCY_S)
            line = '%.4f,%.4f,%.4f\r\n' % (n + self.rng.gauss(0, .001), e + self.rng.gauss(0, .001), 0.3)
            for msg in self.stream.feed(line.encode('ascii'), self.t):
                self.m.on_gnss(msg)

    def run(self, seconds, dt=0.02):
        for _ in range(int(round(seconds / dt))):
            self.t = round(self.t + dt, 3)
            self.sense()
            if round(self.t * 1000) % 50 == 0:
                vx, wz, select = self.m.tick(self.t, self.motion)
                self.selects.append(select)
                if select is True:
                    self.motion = 'NAVIGATION'
                elif select is False:
                    self.motion = 'IDLE'
                self.cmd = vx if self.motion == 'NAVIGATION' else 0.0
            target = self.cmd if self.motion == 'NAVIGATION' else 0.0
            self.v += max(-dt, min(dt, target - self.v))
            step = self.v * dt
            self.x += step * math.cos(self.yaw)
            self.y += step * math.sin(self.yaw)
            self.odo += abs(step)
            self.hist.append((self.t, self.x, self.y, self.yaw))
            del self.hist[:-200]


def nozzle_error(pose, car):
    """融合推出来的喷头地面点（后轴 + 车头 × 棱镜杠杆臂，地面上、不含棱镜高）− 真喷头，(东, 北) m。"""
    ax, ay = rules.TS_PRISM_XY
    out = []
    for x, y, yaw in ((pose.x, pose.y, pose.yaw), (car.x, car.y, car.yaw)):
        c, s = math.cos(yaw), math.sin(yaw)
        out.append((x + c * ax - s * ay, y + s * ax + c * ay))
    return out[0][0] - out[1][0], out[0][1] - out[1][1]


def mission(*, no_imu=False):
    dual, _ = gen5_configs()
    cfg = line_node.total_station_config(dual, no_imu=no_imu)
    fusion = gf.GnssFusion(cfg)
    fusion.set_origin(rules.TS_ORIGIN_LAT, rules.TS_ORIGIN_LON, rules.TS_ORIGIN_HEIGHT_M)
    m = LineMission(fusion, gf, single_config=cfg)
    if no_imu:
        m.position_source = STATION_NO_IMU
    return m, fusion


def orient(m, car):
    ok, msg = m.command({'cmd': 'route_orient'}, car.t)
    assert ok, msg
    for _ in range(200):
        car.run(0.1)
        if m.phase == 'IDLE':
            break
    return m.message


class TotalStationMission(unittest.TestCase):
    def test_prism_relock_keeps_heading_updated_by_imu(self):
        m, fusion = mission()
        car = Car(m)
        car.run(1.)
        self.assertIn('车头已确定',orient(m,car))
        car.run(1.)
        before = fusion.pose(car.t)
        # 遮挡期间没有棱镜点，IMU 与轮速仍收到向左转动的观测。
        for _ in range(150):
            dt,rate=.02,math.radians(10.)
            car.t=round(car.t+dt,3)
            car.yaw+=rate*dt
            car.imu_yaw+=rate*dt
            m.on_imu(car.t,rate,car.imu_yaw,roll=0.,pitch=0.)
            m.on_wheel(car.t,0.,rate)
            car.hist.append((car.t,car.x,car.y,car.yaw))
        held=fusion.pose(car.t)
        # 丢了 3 s，超过 TS_LOST_STOP_S（2 s）：位置不能用、车要停；车头照样由 IMU 保持
        self.assertFalse(held.usable_for_control)
        self.assertEqual(held.yaw_source,'imu')
        self.assertIn('rtk_fixed_timeout',held.reasons)
        self.assertNotIn('heading_uninitialized',held.reasons)
        self.assertAlmostEqual(math.degrees(held.yaw-before.yaw),30.,delta=.2)
        car.run(1.)
        locked=fusion.pose(car.t)
        self.assertTrue(locked.usable_for_control)
        self.assertNotIn('rtk_hold',locked.reasons)
        self.assertNotIn('rtk_fixed_timeout',locked.reasons)
        self.assertAlmostEqual(math.degrees(locked.yaw-held.yaw),0.,delta=.2)
        self.assertEqual(m.command({'cmd':'route_orient'},car.t),(True,'车头已确定'))
        self.assertEqual(m.phase,'IDLE')

    def test_config_is_the_prism_with_tilt_compensation(self):
        dual, _ = gen5_configs()
        cfg = line_node.total_station_config(dual)
        self.assertEqual(cfg.antenna_xy, tuple(rules.TS_PRISM_XY))
        self.assertEqual(cfg.antenna_height_m, rules.TS_PRISM_HEIGHT_M)
        self.assertTrue(cfg.tilt_compensation_enabled)
        self.assertEqual(cfg.secondary_baseline_m, 0.0)                     # 没有副天线

    def test_heading_from_a_short_drive_and_position_in_total_station_coordinates(self):
        for yaw in (-150.0, 30.0, 100.0):
            with self.subTest(yaw=yaw):
                m, fusion = mission()
                car = Car(m, yaw_deg=yaw)
                car.run(1.0)
                self.assertEqual(m.antenna_mode, 'single')
                self.assertIn('heading_uninitialized', fusion.pose(car.t).reasons)   # 全站仪没有方向：停着定不了
                text = orient(m, car)
                self.assertTrue(text.startswith('车头已确定'), text)
                car.run(0.5)
                pose = fusion.pose(car.t)
                self.assertLess(abs(math.degrees(gf._wrap(pose.yaw - car.yaw))), 1.0)
                # 车的本地坐标就是全站仪坐标：喷头（棱镜正下方）直接和真值比。后轴中心按车头推回去，车头刚定完差 0.1–0.5°，
                # 喷头在后轴右 0.445 m，后轴沿车头方向会差 2–5 mm，那是车头的事，不是全站仪的
                self.assertLess(math.hypot(*nozzle_error(pose, car)), 0.003)
                self.assertLess(math.hypot(pose.x - car.x, pose.y - car.y), 0.008)

    def test_tilted_car_prism_offset_is_taken_out(self):
        """车身横滚 2°、棱镜高 1 m：棱镜往右偏 3.5 cm，融合按 IMU 横滚扣掉，后轴位置照样对（不扣就错 3.5 cm）。"""
        m, fusion = mission()
        car = Car(m, yaw_deg=60.0, roll_deg=2.0)
        car.run(1.0)
        self.assertTrue(orient(m, car).startswith('车头已确定'))
        car.run(0.5)
        pose = fusion.pose(car.t)
        shift = rules.TS_PRISM_HEIGHT_M * math.sin(car.roll)
        self.assertGreater(shift, 0.03)
        self.assertLess(math.hypot(*nozzle_error(pose, car)), 0.004)

    def test_section_options_select_coarse_turn_for_both_station_modes(self):
        m, _ = mission()
        for source in ('gnss', 'total_station', STATION_NO_IMU):
            m.position_source = source
            self.assertEqual(m.section_options()['coarse_pivot'], source != 'gnss')

    def test_route_start_orients_then_runs_on_total_station_coordinates(self):
        for no_imu in (False, True):
            with self.subTest(no_imu=no_imu):
                self._start_route(no_imu)

    def _start_route(self, no_imu):
        m, _ = mission(no_imu=no_imu)
        car = Car(m, yaw_deg=40.0, use_imu=not no_imu)
        car.run(1.0)
        c, s = math.cos(car.yaw), math.sin(car.yaw)
        fx, fy = m.nozzle or (0.0, 0.0)
        ox, oy = car.x + c * fx - s * fy, car.y + s * fx + c * fy
        route = dict(kind='path', points=[[ox + d * c, oy + d * s] for d in (6.0, 12.0)], closed=False, laps=1, cruise=0.8)
        ok, msg = m.command({'cmd': 'route_start', 'route': route}, car.t)
        self.assertTrue(ok, msg)
        phases = [m.phase]
        for _ in range(300):
            car.run(0.05)
            if m.phase != phases[-1]:
                phases.append(m.phase)
            if m.phase == 'RUNNING':
                break
        self.assertEqual(phases, ['ORIENTING', 'SELECTING', 'RUNNING'])


class WithoutImu(unittest.TestCase):
    def test_initial_heading_and_pivot_use_only_prism_and_wheels(self):
        m, fusion = mission(no_imu=True)
        car = Car(m, use_imu=False)
        car.run(1.0)
        self.assertIn('heading_uninitialized', fusion.pose(car.t).reasons)
        self.assertIn('车头已确定', orient(m, car))
        car.run(0.5)
        self.assertFalse(fusion.config.tilt_compensation_enabled)
        self.assertIsNone(m.path_cfg.straight_imu_first)

        rate = math.radians(30)
        for _ in range(150):
            car.t = round(car.t + .02, 3)
            car.yaw += rate * .02
            car.hist.append((car.t, car.x, car.y, car.yaw))
            car.sense(rate)
            pose = fusion.pose(car.t)
            self.assertTrue(pose.usable_for_control, (car.t, pose.reasons))
            self.assertEqual(pose.yaw_source, 'wheel_course')
        self.assertAlmostEqual(math.degrees(gf._wrap(pose.yaw - car.yaw)), 0.0, delta=2.0)

    def test_heading_uncertainty_alone_does_not_block_fresh_prism_and_wheels(self):
        m, fusion = mission(no_imu=True)
        car = Car(m, use_imu=False)
        car.run(1.0)
        self.assertIn('车头已确定', orient(m, car))
        car.run(.5)
        cov = list(fusion._s.p)
        cov[7] = math.radians(3.48) ** 2
        fusion._s.p = tuple(cov)
        pose = fusion._pose()
        self.assertAlmostEqual(math.degrees(pose.sigma_yaw), 3.48)
        self.assertTrue(pose.usable_for_control, pose.reasons)
        self.assertNotIn('heading_uncertain', pose.reasons)

    def test_missing_wheels_or_prism_stops_and_wheel_gap_clears_heading(self):
        m, fusion = mission(no_imu=True)
        car = Car(m, use_imu=False)
        car.run(1.0)
        self.assertIn('车头已确定', orient(m, car))
        car.run(.5)
        for _ in range(125):
            car.t = round(car.t + .02, 3)
            m.on_wheel(car.t, 0.0, 0.0)
        pose = fusion.pose(car.t)
        self.assertFalse(pose.usable_for_control)
        self.assertIn('rtk_fixed_timeout', pose.reasons)
        car.run(.5)
        self.assertTrue(fusion.pose(car.t).usable_for_control)
        for _ in range(20):
            car.t = round(car.t + .02, 3)
            car.sense(wheel=False)
        self.assertIn('wheel_stale', fusion.pose(car.t).reasons)
        car.run(.5)
        self.assertIn('heading_uninitialized', fusion.pose(car.t).reasons)
        self.assertIn('车头已确定', orient(m, car))

    def test_mode_round_trip_and_shared_station_routes(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        import app_link

        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'position_mode.json'
            current = Selection.load(path, rollback=Path(tmp) / 'missing')
            self.assertTrue(current.select('total_station'))
            station = Selection.load(path)
            self.assertTrue(station.select(STATION_NO_IMU))
            selected = Selection.load(path)
            self.assertEqual(json.loads(path.read_text())['source'], 'total_station')
            self.assertEqual(selected.source, STATION_NO_IMU)
            self.assertEqual(selected.mission_dir, station.mission_dir)
        request = app_link.parse_command(json.dumps(dict(type='position_mode', id='mode-1', source=STATION_NO_IMU)))
        self.assertEqual(request['source'], STATION_NO_IMU)
        snap = {'line': {'_rx_monotonic': 10.0, 'position_mode': STATION_NO_IMU},
                'gnss': {'_rx_monotonic': 10.0, 'source': STATION_NO_IMU, 'total_station': {}}}
        tel = app_link.build_telemetry(snap, now=10.0, seq=1)
        self.assertEqual(tel['position_mode']['active'], STATION_NO_IMU)
        self.assertIn(STATION_NO_IMU, tel['position_mode']['supported'])


class NodeEntry(unittest.TestCase):
    def test_rtk_service_runs_the_total_station_node_in_total_station_mode(self):
        import rtk_node
        import total_station_node
        with mock.patch.object(rules, 'POSITION_SOURCE', 'total_station'), \
                mock.patch.object(total_station_node, 'main', return_value='ts') as ts_main:
            self.assertEqual(rtk_node.main(), 'ts')
        ts_main.assert_called_once()

    def test_node_publishes_fixes_and_status(self):
        import total_station_node
        node = total_station_node.TotalStationNode(link=mock.Mock(kind='bluetooth', name='AA:BB'), clock=lambda: 10.0,
                                                   start=False)
        # 两点相距 2 cm（12-02 起有跳变检查：同一时刻收到、相距几米的两点会丢一个）
        self.assertEqual(node.feed_bytes(b'1.0,2.0,0.5\r\n1.02,2.0,0.5\r\n', 10.0), 2)
        raw = node.publishers_['/gnss/raw'].sent
        self.assertEqual(len(raw), 2)
        self.assertEqual(len(node.publishers_['/gnss/fix'].sent), 2)
        st = node.status(10.2)
        self.assertEqual((st['rtk'], st['antenna_mode'], st['source']), ('FIXED', 'single', 'total_station'))
        self.assertEqual(st['total_station']['points'], 2)
        self.assertEqual(node.status(12.0)['rtk'], 'NONE')                  # 1 s 没点：显示无解


if __name__ == '__main__':
    unittest.main()
