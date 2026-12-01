#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全站仪节点（user_rules.POSITION_SOURCE = 'total_station' 时由 rtk_node 启动入口改跑这个，部署、服务名不变）：
把全站仪测到的棱镜坐标换成和卫星一样的定位消息发出去（total_station.TotalStationStream），
走直线节点（融合、作业）不用知道定位是卫星还是全站仪。

数据从哪来（user_rules.TS_INPUT）：
    'ln160'（默认，2026-12-01）：仪器只认一条蓝牙连接，由 ln160 节点连。本节点不开蓝牙，订阅 ln160 节点发的
          /ln160/field（读数有效且设站有效时棱镜的场地坐标，见 ts_station.py）和 /ln160/status（锁定、频率、设站状态）。
          这里再把一道关：读数质量不是 valid / averaging、设站无效、点太旧都不出定位，不沿用上一点。
    'text'：原来的「北, 东, 高」文本行，给别的型号用。连接：user_rules.TS_BT_MAC 填了就由车主动连全站仪的 RFCOMM（通道 TS_BT_CHANNEL）；不填读串口 TS_SERIAL_PORT
          （rfcomm bind 好的 /dev/rfcomm0 或 USB 串口，TS_BAUD）。TS_RECONNECT_S 没收到能用的点就断开重连
    /gnss/raw      std_msgs/String JSON，每个棱镜点一条 kind 'fix'（字段同 um982 主天线定位，antenna_mode 'single'）；
                   时间是本机单调时钟的测量时刻（收到时刻 − TS_LATENCY_S）
    /gnss/status   std_msgs/String JSON，2 Hz：和 rtk_node 一样的顶层字段（rtk、sats、sigma_h、antennas……）给 app，
                   另有 total_station（连接、点数、频率、最近一点坐标）
    /gnss/fix      sensor_msgs/NavSatFix，棱镜位置（经纬度是全站仪本地坐标反算的，见 total_station）
不发测向（全站仪没有车头方向），车头由融合按 IMU + 棱镜轨迹定。"""
import json
import math
import signal
import socket
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

import runtime_config  # noqa: F401  服务直接运行本脚本时把仓库根目录加进 sys.path
import user_rules as rules
from robot_core.service_watchdog import watchdog
from total_station import TotalStationStream, TsConfig

RATE_WINDOW_S = 2.0
FIELD_MAX_AGE_S = 0.5        # /ln160/field 里的点收到时已经这么旧（ROS 积压）就不用了
LN160_STATUS_STALE_S = 2.0   # /ln160/status 5 Hz：这么久没来就当 ln160 节点没在跑
LOCK_FRESH_S = 1.0           # 最新 MFILD 这么旧以内才算「锁定」
GOOD_QUALITY = ('valid', 'averaging')


def navsat(m, stamp):
    msg = NavSatFix()
    msg.header.stamp, msg.header.frame_id = stamp, 'total_station'
    msg.status = NavSatStatus(status=2, service=0)
    msg.latitude, msg.longitude, msg.altitude = m['lat'], m['lon'], m['height']
    msg.position_covariance = [m['sigma_e'] ** 2, 0.0, 0.0, 0.0, m['sigma_n'] ** 2, 0.0, 0.0, 0.0, m['sigma_u'] ** 2]
    msg.position_covariance_type = 2
    return msg


class Link:
    """蓝牙 RFCOMM（车主动连）或串口，只读。read() 返回字节（超时为 b''），断了抛 OSError。"""

    def __init__(self, mac, channel, port, baud):
        self.mac, self.channel, self.port, self.baud = mac, channel, port, baud
        self.dev = None
        self.kind = 'bluetooth' if mac else 'serial'

    @property
    def name(self):
        return '%s 通道 %d' % (self.mac, self.channel) if self.mac else self.port

    def open(self):
        if self.mac:
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            s.settimeout(5.0)
            s.connect((self.mac, self.channel))
            s.settimeout(0.2)
            self.dev = s
        else:
            import serial
            self.dev = serial.Serial(self.port, self.baud, timeout=0.2)

    def read(self):
        if self.mac:
            try:
                data = self.dev.recv(4096)
            except socket.timeout:
                return b''
            if not data:
                raise OSError('全站仪断开了')
            return data
        return self.dev.read(4096)

    def close(self):
        dev, self.dev = self.dev, None
        if dev is not None:
            try:
                dev.close()
            except OSError:
                pass


class TotalStationNode(Node):
    def __init__(self, link=None, config=None, clock=time.monotonic, start=True, input_mode=None):
        super().__init__('rtk_node')            # 和卫星节点同名：app、作业记录按这个名字认定位节点
        self.clock = clock
        self.config = config or TsConfig()
        self.stream = TotalStationStream(self.config)
        self.input = input_mode or rules.TS_INPUT
        if self.input not in ('ln160', 'text'):
            raise ValueError("user_rules.TS_INPUT 只能是 'ln160' 或 'text'")
        self.ln160 = None                        # (收到时刻, /ln160/status dict)
        self.dropped = dict(quality=0, station=0, stale=0, bad=0)   # ln160 模式没用上的场地点，按原因计数
        if self.input == 'ln160':
            self.link = None
            start = False                        # 不开蓝牙、不起读线程：ln160 节点连仪器
        else:
            self.link = link or Link(rules.TS_BT_MAC, rules.TS_BT_CHANNEL, rules.TS_SERIAL_PORT, rules.TS_BAUD)
        self.lock = threading.Lock()
        self.connected = False
        self.error = None
        self.connects = 0
        self.times = deque()                     # 最近 RATE_WINDOW_S 内每个点的收到时刻
        self.last_fix = None
        self.running = True
        self.pub_raw = self.create_publisher(String, '/gnss/raw', 50)
        self.pub_status = self.create_publisher(String, '/gnss/status', 1)
        self.pub_fix = self.create_publisher(NavSatFix, '/gnss/fix', 10)
        self.create_timer(0.5, self.publish_status)
        if self.input == 'ln160':
            self.create_subscription(String, '/ln160/field', self.on_field, 50)
            self.create_subscription(String, '/ln160/status', self.on_ln160_status, 5)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        if start:                                # 测试里不起读线程，直接调 handle
            self.reader.start()

    def stamp(self, t):
        """单调时钟时刻 → ROS 时间（消息头）。"""
        now = self.get_clock().now()
        return Time(nanoseconds=now.nanoseconds - int(max(0.0, self.clock() - t) * 1e9)).to_msg()

    def handle(self, data, t_rx):
        """收到一段字节：凑整行、换成定位消息发出去。返回发了几个点。"""
        with self.lock:
            messages = self.stream.feed(data, t_rx)
            for m in messages:
                self.times.append(t_rx)
                self.last_fix = m
            while self.times and t_rx - self.times[0] > RATE_WINDOW_S:
                self.times.popleft()
        for m in messages:
            self.pub_raw.publish(String(data=json.dumps(m, allow_nan=False)))
            self.pub_fix.publish(navsat(m, self.stamp(m['t'])))
        return len(messages)

    # ---- ln160 模式 ----
    def on_field(self, msg):
        try:
            d = json.loads(msg.data)
        except (TypeError, ValueError):
            d = None
        self.handle_field(d, self.clock())

    def on_ln160_status(self, msg):
        try:
            d = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(d, dict):
            with self.lock:
                self.ln160 = (self.clock(), d)

    def handle_field(self, d, now):
        """ln160 节点发来的一个场地点 → 定位消息。只有读数质量 valid / averaging、设站有效、点够新才发；返回发了几个点。"""
        try:
            t = float(d['t'])
            e, n, h = (float(d[k]) for k in ('east', 'north', 'height'))
            ok = all(map(math.isfinite, (t, e, n, h)))
        except (TypeError, KeyError, ValueError):
            ok = False
        why = None
        if not ok:
            why = 'bad'
        elif d.get('quality') not in GOOD_QUALITY:
            why = 'quality'
        elif not d.get('method'):
            why = 'station'
        elif not -0.05 <= now - t <= FIELD_MAX_AGE_S:
            why = 'stale'
        if why is not None:
            with self.lock:
                self.dropped[why] += 1
            return 0
        m = self.stream.message_en(e, n, h, t_rx=t)
        with self.lock:
            self.times.append(t)
            self.last_fix = m
            while self.times and t - self.times[0] > RATE_WINDOW_S:
                self.times.popleft()
        self.pub_raw.publish(String(data=json.dumps(m, allow_nan=False)))
        self.pub_fix.publish(navsat(m, self.stamp(m['t'])))
        return 1

    def ln160_summary(self, now):
        """/ln160/status → 给 App 和开始作业检查的几项：连没连、锁没锁、仪器数据频率、设站。都按真实情况，旧了就当没有。"""
        with self.lock:
            rx, st = self.ln160 if self.ln160 is not None else (None, None)
        if st is None or now - rx > LN160_STATUS_STALE_S:
            return dict(connected=False, ln160_state=None, locked=False,
                        lock_text='全站仪节点没在发状态' if st is not None else '没收到全站仪节点的状态',
                        ln160_hz=0.0, station=dict(valid=False, reason='全站仪节点没在发状态'))
        m = st.get('mfild') or {}
        fresh = m.get('age_s') is not None and m['age_s'] <= LOCK_FRESH_S
        connected = st.get('state') == 'connected'
        locked = connected and fresh and m.get('tracking') == 2 and m.get('quality') in GOOD_QUALITY
        if not connected:
            text = '全站仪没连上'
        elif not fresh:
            text = '没有测量数据'
        else:
            text = m.get('quality_text') or m.get('quality')
        station = st.get('station') or dict(valid=False, reason='ln160 节点没有设站功能（版本太旧）')
        return dict(connected=connected, ln160_state=st.get('state'), locked=locked, lock_text=text,
                    quality=m.get('quality') if fresh else None, ln160_hz=st.get('hz', 0.0),
                    station={k: station.get(k) for k in ('valid', 'method', 'method_text', 'reason', 'created',
                                                         'clockwise', 'capturing', 'check', 'c_check', 'result')})

    def read_loop(self):
        while self.running:
            try:
                self.link.open()
            except Exception as exc:  # noqa: BLE001  没配对、全站仪没开、串口不在：等一会儿再连
                with self.lock:
                    self.connected, self.error = False, '%s：%s' % (self.link.name, exc)
                time.sleep(1.0)
                continue
            with self.lock:
                self.connected, self.error = True, None
                self.connects += 1
            last_point = self.clock()
            try:
                while self.running:
                    data = self.link.read()
                    now = self.clock()
                    watchdog.tick('serial')
                    if data and self.handle(data, now):
                        last_point = now
                    if now - last_point > rules.TS_RECONNECT_S:
                        raise OSError('%.0f s 没收到能用的点' % rules.TS_RECONNECT_S)
            except Exception as exc:  # noqa: BLE001
                with self.lock:
                    self.connected, self.error = False, '%s：%s' % (self.link.name, exc)
            finally:
                self.link.close()
            time.sleep(0.5)

    def status(self, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            ts = self.stream.status(now)
            m = self.last_fix
            fresh = m is not None and now - m['t_rx'] < 1.0
            rate = round(len(self.times) / RATE_WINDOW_S, 1) if self.times and now - self.times[-1] < RATE_WINDOW_S else 0.0
            if self.link is not None:
                ts.update(link=self.link.kind, device=self.link.name, connected=self.connected,
                          connects=self.connects, error=self.error)
            ts.update(input=self.input, rate_hz=rate, dropped=dict(self.dropped))
        if self.input == 'ln160':
            ts.update(link='ln160', device=None, error=None, **self.ln160_summary(now))
        age = None if m is None else round(max(0.0, now - m['t_rx']), 1)
        ant1 = dict(available=fresh, source='TOTAL_STATION', age_s=age, sol=m['sol'] if fresh else None,
                    fix='RTK_FIXED' if fresh else 'NONE', sats_used=None, sats_tracked=None)
        # 顶层字段同 rtk_node（app 照常显示「固定解 / 无解」）；全站仪没有卫星数、差分龄期、测向
        return dict(receiver_ok=fresh, antenna_mode='single', pdop=None,
                    antennas=dict(ant1=ant1, ant2=dict(available=False, source=None, age_s=None, sol=None, fix='NONE',
                                                       sats_used=None, sats_tracked=None, offset_m=None, consistent=None)),
                    rates=dict(fix=rate), crc_errors=0, sol=m['sol'] if fresh else None,
                    rtk='FIXED' if fresh else 'NONE', sats=None, diff_age=None,
                    sigma_h=round(self.config.sigma_m, 4) if fresh else None,
                    heading_sol=None, heading_ok=False, position_baseline=None, baseline_m=None, heading=None,
                    source='total_station', port_open=ts['connected'], port_error=ts['error'],
                    total_station=ts)

    def publish_status(self):
        self.pub_status.publish(String(data=json.dumps(self.status(), allow_nan=False)))

    def shutdown(self):
        self.running = False
        if self.link is not None:
            self.link.close()


def main():
    rclpy.init()
    node = TotalStationNode()
    watchdog.start('ros', 'serial')
    node.create_timer(0.5, lambda: watchdog.tick('ros'))

    def on_signal(_sig=None, _frame=None):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        watchdog.close()
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
