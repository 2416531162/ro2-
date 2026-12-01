#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全站仪（LN-160）模式全链路仿真：一条直线 + 一段圆弧，看喷头误差。不连 ROS、不连蓝牙、不碰车。

跑的是车端真实代码，只把「车」和「传感器」换成仿真：
- 底盘：spray_sim_chassis.Gen5Chassis（Gen5 实车拟合的轮速环、万向轮、扰动）；IMU、轮速同 Gen5Sensors。
- 定位：不发卫星。真值棱镜中心（车体 user_rules.TS_PRISM_XY、离地 TS_PRISM_HEIGHT_M，在喷头正上方）
  → 这台仪器读到的斜距 / 天顶角 / 水平角（ln160_station.Station.observe，加测距、测角噪声，按仪器输出的位数取整）
  → 按真实延迟到车 → ln160.parse_mfild（读数质量）→ ln160_station.StationManager.on_mfild（设站换算成场地坐标）
  → total_station.TotalStationStream.message_en（同 total_station_node.on_site_point，扣 TS_LATENCY_S）
  → LineMission.on_gnss（融合按 line_node.total_station_config：棱镜当单天线、IMU 航向 + 轨迹定车头）。
- 规划、控制、喷阀：spray_sim_runner.run_one 原样（车端整场规划 route_field_start、SectionTracker、虚拟喷阀）。

喷头误差 = 真喷头到图纸线的距离（不看控制器自己估的偏差）。

    python3 radar_system/tools/ln160_sim.py                  # 默认几组：延迟对得上 / 实际比设的晚 50 ms / 早 50 ms
    python3 radar_system/tools/ln160_sim.py --latency 0.18 --assumed 0.10 --seeds 3
"""
import argparse
import math
import os
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'radar_system' / 'tools'), str(ROOT / 'radar_system'), str(ROOT / 'oid_protocol'), str(ROOT)]
os.environ.setdefault('RK3588_ROBOT_CONFIG', str(ROOT / 'robot_core' / 'robot_gen5.json'))

import ln160  # noqa: E402
import ln160_station as st  # noqa: E402
import spray_sim_chassis as gen5  # noqa: E402
import spray_sim_runner as runner  # noqa: E402
import total_station as ts  # noqa: E402
import user_rules as rules  # noqa: E402

# 仪器在场地里的真实位置（场地坐标 = 车的本地坐标）：直线一侧 12 m 外，水平角 0 方向指 37°
TRUE_STATION = st.Station(8.0, -12.0, 0.0, 37.0)
TS_RATE_HZ = 20.0                   # MFILD,0,0：20 Hz
DIST_SIGMA_M = 0.0015               # 跟踪测量的测距噪声（1σ）；LN-160 标称 ±3 mm，跟踪时取 1.5 mm
ANGLE_SIGMA_RAD = math.radians(3.0 / 3600.0)    # 测角噪声 3″（1σ）
JITTER_S = 0.02                     # 蓝牙到车的时间抖动（0–20 ms 均匀）
PRISM_Z = rules.TS_PRISM_HEIGHT_M


def job():
    """20 m 直线接 5 m 半径的半圆（同向接上，不停）。场地坐标，米。"""
    return dict(boundary=[[-4, -3], [28, -3], [28, 13], [-4, 13]], elements=[
        dict(id='line', name='直线 20 m', kind='polyline', points=[[0, 0], [20, 0]]),
        dict(id='arc', name='圆弧 R5 半圈', kind='arc', center=[20, 5], radius=5, start_deg=-90, sweep_deg=180)])


def car_line_node():
    """车上的 line_node（它依赖 rclpy：用测试里的 ROS 桩导入，只用它的 load_fusion_config / total_station_config）。
    不走 spray_sim_chassis.load_fusion_config：它只摘函数文本执行，line_node 现在用到 heading_mount 和多行常量，
    2026-12-01 在 dda48eb 上跑不起来（没改它）。"""
    sys.path.insert(0, str(ROOT / 'tests'))
    import ros_stubs
    ros_stubs.install()
    import line_node
    return line_node


def load_fusion_config(source, gnss_fusion, calibration):
    """车上 line_node.load_fusion_config（读给定标定写成的 fusion.json）→ total_station_config（棱镜当单天线）。"""
    import json
    import tempfile
    ln = car_line_node()
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'fusion.json')
        with open(path, 'w', encoding='utf-8') as fh:
            json.dump(calibration, fh)
        return ln.total_station_config(ln.load_fusion_config(gnss_fusion, path))


class Ln160Sensors(gen5.Gen5Sensors):
    """Gen5Sensors 去掉卫星，换成 LN-160 读数经车端真实换算链路进融合（见模块说明）。"""

    latency_s = rules.TS_LATENCY_S      # 仪器测到车收到的真实延迟（run() 按参数改）
    assumed_s = rules.TS_LATENCY_S      # 车端以为的延迟（TS_LATENCY_S）
    clockwise = rules.TS_LN160_HZ_CLOCKWISE        # 车端设的方向（TS_LN160_HZ_CLOCKWISE）
    true_clockwise = None                           # 仪器真实方向；None = 和车端设的一样
    last = None

    def __init__(self, seed, fusion, mission, car, calibration, *, t0=0.0, wheel_detail=True):
        super().__init__(seed, fusion, mission, car, calibration, t0=t0, wheel_detail=wheel_detail)
        self.next['gnss'] = math.inf        # 不发卫星
        self.next['ts'] = t0
        self.ts_rng = random.Random(seed * 7919 + 11)
        self.manager = st.StationManager(None, clockwise=self.clockwise, qualities=tuple(rules.TS_LN160_QUALITIES))
        s = TRUE_STATION.as_dict()
        ok, why = self.manager.command(dict(action='manual', **s), t0, t0)
        assert ok, why
        self.stream = ts.TotalStationStream(ts.TsConfig(latency_s=self.assumed_s))
        self.delivered = 0
        Ln160Sensors.last = self

    def step(self, t):
        if t >= self.next['ts'] - 1e-9:
            self.next['ts'] += 1.0 / TS_RATE_HZ
            px, py = self._body(rules.TS_PRISM_XY)
            true_cw = self.clockwise if self.true_clockwise is None else self.true_clockwise
            d, v, h = TRUE_STATION.observe((px, py, PRISM_Z), true_cw)
            rng = self.ts_rng
            d += rng.gauss(0.0, DIST_SIGMA_M)
            v += rng.gauss(0.0, ANGLE_SIGMA_RAD) / (2 * math.pi)
            h = (h + rng.gauss(0.0, ANGLE_SIGMA_RAD) / (2 * math.pi)) % 1.0
            # 仪器输出的位数：斜距 0.1 mm、角度 1e-8 圈；锁定、补偿内、没整平、竖直角正常
            fields = ['%.4f' % d, '%.8f' % v, '%.8f' % h, '2', '2', '0', '1', '0', '0', '0']
            frame = ln160.parse_mfild(fields)
            t_rx = t + self.latency_s + rng.uniform(0.0, JITTER_S)
            self._later(t_rx, lambda frame=frame, t_rx=t_rx: self._deliver(frame, t_rx))
        super().step(t)

    def _deliver(self, frame, t_rx):
        p = self.manager.on_mfild(frame, t_rx, t_rx)
        if p is None:
            return
        self.delivered += 1
        self.mission.on_gnss(self.stream.message_en(p['east'], p['north'], p['z'], p['t_mono']))


def run_one(seed, latency_s, assumed_s, clockwise, max_seconds, true_clockwise=None):
    """一个种子：静止预热 → 定车头（route_orient，同 App 单点「定车头」，单天线 / 全站仪没有测向要先走一点）
    → 车端整场规划（FieldPlanService）→ route_field_start → 跑完。喷头误差按 spray_sim_runner 同样的方法算。"""
    import gnss_fusion
    import line_mission
    from field_plan_service import FieldPlanService
    from field_planner import parse_strokes
    from robot_core.config import CONTROL_DT

    nozzle_forward, nozzle_left = rules.TS_PRISM_XY
    car = gen5.Gen5Chassis(seed)
    car.x, car.y, car.yaw = -3.0, -1.5, 0.0
    fusion = gnss_fusion.GnssFusion(load_fusion_config(ROOT, gnss_fusion, dict(gen5.CALIBRATION_DEFAULT)))
    fusion.set_origin(rules.TS_ORIGIN_LAT, rules.TS_ORIGIN_LON, rules.TS_ORIGIN_HEIGHT_M)
    mission = line_mission.LineMission(fusion, gnss_fusion, single_config=fusion.config)
    Ln160Sensors.latency_s, Ln160Sensors.assumed_s, Ln160Sensors.clockwise = latency_s, assumed_s, clockwise
    Ln160Sensors.true_clockwise = true_clockwise
    sensors = Ln160Sensors(seed, fusion, mission, car, dict(gen5.CALIBRATION_DEFAULT))
    dt, t, next_ctrl = 0.005, 0.0, 0.0
    motion = 'IDLE'

    def advance(until, stop=None):
        nonlocal t, next_ctrl, motion
        while t < until:
            t = round(t + dt, 6)
            sensors.step(t)
            if t >= next_ctrl - 1e-9:
                next_ctrl += CONTROL_DT
                sensors.control_tick(t)
                vx, wz, select = mission.tick(t, motion)
                if select is True:
                    motion = 'NAVIGATION'
                elif select is False:
                    motion = 'IDLE'
                car.command(t, vx if motion == 'NAVIGATION' else 0.0, wz if motion == 'NAVIGATION' else 0.0)
                if stop is not None and stop():
                    return True
            car.step(t, dt)
        return False

    advance(3.0)
    ok, why = mission.command({'cmd': 'route_orient'}, t)
    if not ok:
        raise RuntimeError('定车头没开始：%s' % why)
    advance(t + 60.0, lambda: mission.phase == 'IDLE')
    advance(t + 1.0)
    line = mission.status()
    line.update(_rx_monotonic=t, motion_mode='IDLE')
    planner = FieldPlanService()
    preview = planner.prepare(dict(origin=mission._origin(), job=job(), nozzle=[nozzle_forward, -nozzle_left],
                                   paint_speed=0.8, transit_speed=1.0, turn='arc', turn_radius=1.0), line, t)
    plan = planner.get(preview['token'], t)
    ok, why = mission.command(dict(cmd='route_field_start', field_plan=plan, allow_outside=True), t)
    if not ok:
        raise RuntimeError('任务没开始：%s' % why)
    strokes = {s_['id']: s_ for s_ in parse_strokes(job()['elements'])[0]}
    errors, per, head = [], {}, {}
    last = None
    run_m = 0.0
    t0 = t

    def sample():
        nonlocal last, run_m
        tracker = mission.tracker
        m = plan['motions'][tracker.index]
        stroke = strokes.get(m['element_id'])
        if not (stroke and runner.painting_now(mission, plan, tracker.index, tracker)):
            last = None
            return tracker.st.state in ('DONE', 'ABORTED')
        q = runner.nozzle((car.x, car.y, car.yaw), nozzle_forward, -nozzle_left)
        e = runner.distance(q, stroke)
        key = stroke['key'][0] if isinstance(stroke.get('key'), (list, tuple)) else m['element_id']
        errors.append(e)
        per.setdefault(key, []).append(e)
        if last is None or last[0] != key:
            run_m = 0.0
        else:
            run_m += math.dist(q, last[1])
        if run_m < runner.HEAD_M:
            head.setdefault(key, []).append(e)
        last = (key, q)
        return False

    done = advance(t0 + max_seconds, sample)
    st_ = mission.tracker.st
    names = {e['id']: e['name'] for e in job()['elements']}
    return dict(seed=seed, state=st_.state if done else 'TIMEOUT', reason=st_.reason, seconds=t - t0,
                truth=runner.metrics(errors), head=runner.metrics(sum(head.values(), [])),
                elements=[dict(name=names.get(k, k), **runner.metrics(v)) for k, v in per.items()],
                delivered=sensors.delivered, latency=mission.status().get('gnss_latency'))


def run(latency_s, assumed_s, seeds=1, seed=1, max_seconds=240, clockwise=None, true_clockwise=None):
    cw = rules.TS_LN160_HZ_CLOCKWISE if clockwise is None else clockwise
    out = []
    for i in range(seeds):
        try:
            out.append(run_one(seed + i, latency_s, assumed_s, cw, max_seconds, true_clockwise))
        except RuntimeError as exc:        # 定车头 / 开始不成功（比如方向设反）：如实报出来
            empty = runner.metrics([])
            out.append(dict(seed=seed + i, state='FAILED', reason=str(exc), seconds=0.0, truth=empty, head=empty,
                            elements=[], delivered=0, latency=None))
    return dict(runs=out)


def latency_text(lat):
    if not isinstance(lat, dict):
        return '—'
    return '用 %s ms（估计 %s ms）' % tuple('—' if lat.get(k) is None else '%.0f' % (lat[k] * 1000)
                                     for k in ('value_s', 'estimate_s'))


def cm(x):
    return '—' if x is None else '%.1f' % (x * 100.0)


def report(title, result):
    lines = ['## ' + title]
    for r in result['runs']:
        lines.append('种子 %d：%s（%s），%.0f s，全站仪点 %d 个，车端在线延迟估计 %s' % (
            r['seed'], r['state'], r['reason'] or '', r['seconds'], r['delivered'], latency_text(r['latency'])))
        lines.append('  全部喷线  p95 %s cm  最大 %s cm  均方根 %s cm（%d 个控制周期）' % (
            cm(r['truth']['p95_m']), cm(r['truth']['max_m']), cm(r['truth']['rms_m']), r['truth']['samples']))
        lines.append('  线头 1 m  p95 %s cm  最大 %s cm' % (cm(r['head']['p95_m']), cm(r['head']['max_m'])))
        for e in r['elements']:
            lines.append('  %-10s p95 %s cm  最大 %s cm  均方根 %s cm' % (e['name'], cm(e['p95_m']), cm(e['max_m']),
                                                                      cm(e['rms_m'])))
    return '\n'.join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--latency', type=float, help='真实延迟 s（默认跑三组：等于 / 晚 50 ms / 早 50 ms）')
    p.add_argument('--assumed', type=float, default=rules.TS_LATENCY_S, help='车端设的 TS_LATENCY_S')
    p.add_argument('--seeds', type=int, default=2)
    p.add_argument('--max-seconds', type=float, default=240)
    p.add_argument('--wrong-hz', action='store_true', help='仪器真实水平角方向和车端设的相反（看方向设反会怎样）')
    args = p.parse_args()
    if args.wrong_hz:
        result = run(args.assumed, args.assumed, seeds=args.seeds, max_seconds=args.max_seconds,
                     true_clockwise=not rules.TS_LN160_HZ_CLOCKWISE)
        print(report('水平角方向设反（延迟对得上）', result))
        return
    cases = ([(args.latency, args.assumed)] if args.latency is not None else
             [(args.assumed, args.assumed), (args.assumed + 0.05, args.assumed), (args.assumed - 0.05, args.assumed)])
    for latency, assumed in cases:
        result = run(latency, assumed, seeds=args.seeds, max_seconds=args.max_seconds)
        print(report('真实延迟 %.0f ms，车端设 %.0f ms' % (latency * 1000, assumed * 1000), result))
        print()


if __name__ == '__main__':
    main()
