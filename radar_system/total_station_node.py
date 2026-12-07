#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""全站仪节点（user_rules.POSITION_SOURCE = 'total_station' 时由 rtk_node 启动入口改跑这个，部署、服务名不变）：
拿到棱镜的场地坐标，换成和卫星一样的定位消息发出去（total_station.TotalStationStream），
走直线节点（融合、作业）不用知道定位是卫星还是全站仪。

    输入（user_rules.TS_INPUT）：
      'ln160'（默认，2026-12-01）：不开蓝牙。仪器同时只认一个蓝牙连接，由 ln160 节点连 LN-160（它管 LN 协议、
          App 控制和设站），本节点订阅它换算好的场地点 /ln160/site_point（只在读数有效、坐标系有效时才有），
          和它的状态 /ln160/status（连接、锁定、设站，给 App 和开始作业检查）。
          时刻用 ln160 节点收到那一帧的本机单调时钟（同一台车，进程间一致）减 TS_LATENCY_S。
      'text'：原来的路子。TS_BT_MAC 填了就由车主动连全站仪的 RFCOMM（通道 TS_BT_CHANNEL）；不填读串口 TS_SERIAL_PORT
          （rfcomm bind 好的 /dev/rfcomm0 或 USB 串口，TS_BAUD）。TS_RECONNECT_S 没收到能用的点就断开重连
    /gnss/raw      std_msgs/String JSON，每个棱镜点一条 kind 'fix'（字段同 um982 主天线定位，antenna_mode 'single'）；
                   时间是本机单调时钟的测量时刻（收到时刻 − TS_LATENCY_S）
    /gnss/status   std_msgs/String JSON，2 Hz：和 rtk_node 一样的顶层字段（rtk、sats、sigma_h、antennas……）给 app，
                   另有 total_station（连接、点数、频率、最近一点坐标；ln160 输入时还有 ln160 锁定 / 设站摘要和
                   start_problem：全站仪模式不能开始作业的原因，能开始为 null，line_node 开始作业前看它）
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
from total_station import JumpGate, TotalStationStream, TsConfig, ln160_summary, start_problem

RATE_WINDOW_S = 2.0
STAKE_POINT_MAX_AGE_S = 0.5
SITE_POINT_MAX_AGE_S = 1.0     # ln160 节点转过来的点收到时刻离现在超过这么久（积压、时钟不对）不用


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
    def __init__(self, link=None, config=None, clock=time.monotonic, start=True, input_kind=None,
                 wall=time.time, position_source='total_station'):
        super().__init__('rtk_node')            # 和卫星节点同名：app、作业记录按这个名字认定位节点
        self.clock, self.wall = clock, wall
        self.position_source = position_source
        self.config = config or TsConfig()
        self.stream = TotalStationStream(self.config)
        self.input = input_kind or rules.TS_INPUT
        if self.input not in ('ln160', 'text'):
            raise ValueError("TS_INPUT 只能是 'ln160' 或 'text'")
        self._auto_origin_at = -math.inf
        self.ln160 = None                        # 最近一次 /ln160/status（dict）
        self.site_rejected = 0
        self.jumps = JumpGate()                  # 物理上不可能的跳变直接丢（user_rules.TS_JUMP_*）
        if self.input == 'ln160':
            self.link = None                     # 不碰蓝牙：仪器由 ln160 节点连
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
        self.create_timer(0.1, self.publish_status)
        if self.input == 'ln160':
            self.pub_station_command = self.create_publisher(String, '/ln160/command', 10)
            self.create_subscription(String, '/ln160/site_point', self.on_site_point, 50)
            self.create_subscription(String, '/ln160/status', self.on_ln160_status, 5)
            self.reader = None
            return
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        if start:                                # 测试里不起读线程，直接调 handle
            self.reader.start()

    def stamp(self, t):
        """单调时钟时刻 → ROS 时间（消息头）。"""
        now = self.get_clock().now()
        return Time(nanoseconds=now.nanoseconds - int(max(0.0, self.clock() - t) * 1e9)).to_msg()

    def feed_bytes(self, data, t_rx):
        """收到一段字节：凑整行、换成定位消息发出去。返回发了几个点。"""
        with self.lock:
            messages = self.stream.feed(data, t_rx)
        return self._publish(messages, t_rx)

    def on_site_point(self, msg, now=None):
        """ln160 节点的一个场地点（JSON）→ 定位消息。返回发了几个点（0 或 1）。
        ln160 节点只在读数有效、坐标系有效时才发；这里再挡一次格式不对、太旧的。"""
        now = self.clock() if now is None else now
        try:
            d = json.loads(msg.data)
            e, n, z, t_rx = (float(d[k]) for k in ('east', 'north', 'z', 't_mono'))
        except (TypeError, ValueError, KeyError):
            self.site_rejected += 1
            return 0
        if not all(map(math.isfinite, (e, n, z, t_rx))) or not -0.5 <= now - t_rx <= SITE_POINT_MAX_AGE_S:
            self.site_rejected += 1
            return 0
        with self.lock:
            m = self.stream.message_en(e, n, z, t_rx)
            m['ln160'] = {k: d.get(k) for k in ('quality', 'mode', 'generation', 'frame')}
        return self._publish([m], t_rx)

    def on_ln160_status(self, msg):
        try:
            d = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if not isinstance(d, dict):
            return
        with self.lock:
            self.ln160 = d
        station = d.get('station') or {}
        mfild = d.get('mfild') or {}
        now = self.clock()
        if (station.get('mode') == 'none' and not station.get('known') and not station.get('capture')
                and d.get('state') == 'connected' and mfild.get('quality') in rules.TS_LN160_QUALITIES
                and 0 <= (mfild.get('age_s') if mfild.get('age_s') is not None else math.inf) <= STAKE_POINT_MAX_AGE_S
                and now - self._auto_origin_at >= 2.0):
            self._auto_origin_at = now
            self.pub_station_command.publish(String(data='{"op":"station","action":"auto_origin"}'))

    def _publish(self, messages, t_rx):
        with self.lock:
            keep = []
            for m in messages:
                p = m.get('total_station') or {}
                generation = (m.get('ln160') or {}).get('generation')
                if self.jumps.accept(m['t'], p.get('east', 0.0), p.get('north', 0.0), generation):
                    keep.append(m)
            messages = keep
            for m in messages:
                self.times.append(t_rx)
                self.last_fix = m
            while self.times and t_rx - self.times[0] > RATE_WINDOW_S:
                self.times.popleft()
        for m in messages:
            self.pub_raw.publish(String(data=json.dumps(m, allow_nan=False)))
            self.pub_fix.publish(navsat(m, self.stamp(m['t'])))
        return len(messages)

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
                    if data and self.feed_bytes(data, now):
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
            if self.input == 'ln160':
                summary = ln160_summary(self.ln160, self.wall())
                age_fix = None if m is None else max(0.0, now - m['t_rx'])
                ts.update(link='ln160', device='ln160 节点', input='ln160',
                          connected=bool(summary and summary.get('state') == 'connected'),
                          connects=None, error=None if summary is None else summary.get('error'), rate_hz=rate,
                          ln160=summary, site_rejected=self.site_rejected, jumps=self.jumps.status(),
                          start_problem=start_problem(summary, age_fix, rules.TS_START_MAX_AGE_S,
                                                      tuple(rules.TS_LN160_QUALITIES)))
                station = (summary or {}).get('station') or {}
                if (m is not None and not ts['start_problem'] and age_fix <= STAKE_POINT_MAX_AGE_S
                        and station.get('applied_at') is not None
                        and station['applied_at'] == (m.get('ln160') or {}).get('frame')):
                    point = m['total_station']
                    ts['prism'] = dict(east=point['east'], north=point['north'], sample_mono=m['t_rx'],
                                       frame=station['applied_at'])
            else:
                ts.update(link=self.link.kind, device=self.link.name, input='text', connected=self.connected,
                          connects=self.connects, error=self.error, rate_hz=rate, jumps=self.jumps.status())
        age = None if m is None else round(max(0.0, now - m['t_rx']), 1)
        ant1 = dict(available=fresh, source='TOTAL_STATION', age_s=age, sol=m['sol'] if fresh else None,
                    fix='RTK_FIXED' if fresh else 'NONE', sats_used=None, sats_tracked=None)
        # 顶层字段同 rtk_node（app 照常显示「固定解 / 无解」）；全站仪没有卫星数、差分龄期、测向
        return dict(receiver_ok=fresh, antenna_mode='single', pdop=None,
                    antennas=dict(ant1=ant1, ant2=dict(available=False, source=None, age_s=None, sol=None, fix='NONE',
                                                       sats_used=None, sats_tracked=None, offset_m=None, consistent=None)),
                    rates=dict(fix=rate), crc_errors=0, sol=m['sol'] if fresh else None,
                    rtk='FIXED' if fresh else 'NONE', sats=0, diff_age=None,
                    sigma_h=round(self.config.sigma_m, 4) if fresh else None,
                    heading_sol=None, heading_ok=False, position_baseline=None, baseline_m=None, heading=None,
                    source=self.position_source, port_open=ts['connected'], port_error=ts['error'],
                    total_station=ts)

    def publish_status(self):
        self.pub_status.publish(String(data=json.dumps(self.status(), allow_nan=False)))

    def shutdown(self):
        self.running = False
        if self.link is not None:
            self.link.close()


def main(selection=None):
    rclpy.init()
    node = TotalStationNode(position_source=selection.source if selection else 'total_station')
    # ln160 输入时没有读线程，不看 'serial'（不然看门狗等不到心跳会让 systemd 重启服务）
    if node.input == 'ln160':
        watchdog.start('ros')
    else:
        watchdog.start('ros', 'serial')
    if selection is not None:
        node.create_timer(0.5, selection.check)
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
