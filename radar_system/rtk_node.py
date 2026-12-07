#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""RTK 节点：独占 UM982 串口（雷迅 CUAV 双天线），发布测量和状态；有账号文件时跑 NTRIP 差分。

接收机可以接在车上的 USB 串口，也可以接在安卓平板的串口上：平板 app 把串口原始字节经 TCP 48622
原样转过来（gnss_bridge.TabletSerialServer），或者走蓝牙 RFCOMM（gnss_bridge.BluetoothSerialServer，
平板不用连车的 WiFi），或者走 CAN（gnss_bridge.CanSerialBridge，平板 MCU 的 CAN 口接车的 can0），或者走 USB 数据线
（gnss_bridge.TabletUsbSerial，板子 J17 当 USB 设备，启动时 usb_gadget.ensure 建虚拟串口）。几路同时监听，正在出数据的那一路
一直用下去，它 2 s 没数据才换另一路；只有一个例外：USB 线不丢帧，车停着（接收机测速 < 0.05 m/s）且 USB 已连续出数据 1 s
时从 WiFi / 蓝牙 / CAN 换到 USB。几路的数据从不混在一起（换路时解析状态、钟差全部重来，所以车动着不换）。
平板转来的数据（WiFi、蓝牙、CAN、USB 线）的差分由平板用同一个 CORS 账号自己连、
直接写进平板串口，车端这时暂停自己的 CORS（同一账号两处登录会互相顶掉），换回车上串口再连。

    /gnss/raw      std_msgs/String JSON，每条测量一条（fix / heading / vel，字段见 um982.Um982Stream）；
                   时间是本机单调时钟的测量时刻，走直线节点（融合）用它
    /gnss/status   std_msgs/String JSON，2 Hz：定位等级、卫星数、差分龄期、航向、各日志频率、NTRIP 状态；
                   测向有效时 heading.yaw_deg 是双天线测出的车头方向（与 /gnss/heading 同一换算），否则为 null
    /gnss/fix      sensor_msgs/NavSatFix，ANT1 位置（frame_id gnss），协方差 ENU 对角
    /gnss/heading  sensor_msgs/Imu，只有车头方向（ENU，东为 0 逆时针），已扣 ~/rtk/fusion.json 里的安装偏差；
                   航向无效时不发。后两个是 ROS 2 标准消息，Foxglove 地图、rviz2、rosbag、robot_localization 可直接用
    /gnss/usb_bytes std_msgs/UInt8MultiArray，平板 USB 线收到的原始字节原样（攒 0.1 s 一条，不管当前用不用这一路）：
                   接收机 COM2 的全部输出（含原始观测 OBSVMB / OBSVHB、星历）和平板插进来的 CORS 改正数行
                   `$RTCM3,<十六进制>`；作业记录存进 bag，事后精算（PPK）用。车端不解析原始观测

CORS 账号在 ~/rtk/ntrip.env（权限 600，由人手工创建，本节点只读、不打印密码）。没有账号文件时照常
输出单点定位，状态里写明未配置差分。接收机的日志频率和基线配置记录见车上 ~/rtk/README.md。
"""
import position_mode
import argparse
import array
import json
import math
import os
import signal
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import String, UInt8MultiArray

from um982 import RTK_FIXED, RTK_FLOAT, NtripClient, Um982Stream
from gnss_integrity import RtkIntegrity
from ntrip_config import NtripReload
import runtime_config  # bootstraps the release root for direct script launches
import heading_mount
from robot_core.service_watchdog import watchdog
from gnss_bridge import (BT_CHANNEL, CAN_CHANNEL, TABLET_PORT, BluetoothSerialServer, CanSerialBridge, TabletSerialServer,
                         TabletUsbSerial)
import usb_gadget

DEFAULT_PORT = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
                'b0d06fec6eabed1183a10e9aa7669f5d-if00-port0')
DEFAULT_ENV = '~/rtk/ntrip.env'
FUSION_CONFIG = '~/rtk/fusion.json'     # 标定（安装偏差）与走直线节点共用这一份
# 只增加副天线 20 Hz 日志（与主天线 BESTPOS 同频，按测量时刻配对检查两天线距离），不清除已有输出、不写接收机闪存
ANT2_LOG = b'BESTNAVHA 0.05\r\n'
SOURCE_HOLD_S = 2.0                     # 正在用的一路（USB / 平板 WiFi / 平板蓝牙 / 平板 CAN）这么久没数据才换另一路
# 平板转来的几路（WiFi TCP、蓝牙、CAN、USB 线）：差分由平板自己连 CORS，车端暂停自己的 CORS、不往这几路写改正数
TABLET_SOURCES = ('tablet', 'bluetooth', 'can', 'tablet_usb')
SOURCE_TEXT = {'tablet': '串口', 'bluetooth': '蓝牙', 'can': 'CAN', 'tablet_usb': 'USB 线'}
# USB 线接管：车停着（接收机 BESTVEL 水平速度低于这个、1 s 内的）且 USB 连续出数据（间隔不超过 USB_RUN_GAP_S）这么久
USB_TAKEOVER_S = 1.0
USB_RUN_GAP_S = 0.5
USB_TAKEOVER_MAX_SPEED_MPS = 0.05
USB_AUTO = 'auto'                       # --usb-direct 默认：建 J17 的虚拟串口（usb_gadget.ensure）并读它
# /gnss/usb_bytes：USB 线原始字节攒这么久或这么多发一条（约 20 KB/s，一秒 10 条，作业记录写得过来）
USB_BYTES_PERIOD_S = 0.1
USB_BYTES_MAX = 16384

# sensor_msgs/NavSatStatus 的取值（照 nmea_navsat_driver 的对应：单点 FIX、伪距差分 SBAS、RTK 浮点/固定 GBAS）
NO_FIX, FIX, SBAS_FIX, GBAS_FIX = -1, 0, 1, 2
SERVICES = 1 | 2 | 4 | 8               # GPS | GLONASS | 北斗(COMPASS) | Galileo
DIAGONAL_KNOWN = 2
UNKNOWN_VAR = 1e6                       # 横滚、俯仰不知道：给很大的方差


INTEGRITY_FIXED = RTK_FIXED     # 完好性监测只拿固定解比（浮点解本来就不当可信）


def navsat_status(sol):
    if sol in RTK_FIXED or sol in RTK_FLOAT:
        return GBAS_FIX
    if sol == 'PSRDIFF':
        return SBAS_FIX
    if sol == 'SINGLE':
        return FIX
    return NO_FIX


def navsat_fix(m, stamp):
    """/gnss/raw 的 fix 消息 → sensor_msgs/NavSatFix。"""
    msg = NavSatFix()
    msg.header.stamp, msg.header.frame_id = stamp, 'gnss'
    msg.status = NavSatStatus(status=navsat_status(m['sol']), service=SERVICES)
    msg.latitude, msg.longitude, msg.altitude = m['lat'], m['lon'], m['height']
    msg.position_covariance = [m['sigma_e'] ** 2, 0.0, 0.0, 0.0, m['sigma_n'] ** 2, 0.0, 0.0, 0.0, m['sigma_u'] ** 2]
    msg.position_covariance_type = DIAGONAL_KNOWN
    return msg


def heading_valid(m):
    """Um982Stream 已按整周固定 + 基线长度范围判过测向（见 um982.heading_usable），这里只看它的结论。"""
    return bool(m.get('valid'))


def vehicle_yaw(heading_deg, mount_offset_deg=0.0, baseline_yaw_body_deg=-90.0):
    """HEADING（ANT1→ANT2 方向，正北顺时针，度）→ 车头 ENU 偏航（弧度，−π…π）：
    90° − HEADING − 基线在车体系的方向 + 安装偏差，与 gnss_fusion 的换算相同。"""
    yaw = math.radians(90.0 - heading_deg - baseline_yaw_body_deg + mount_offset_deg)
    return math.atan2(math.sin(yaw), math.cos(yaw))


def heading_imu(m, stamp, mount_offset_deg=0.0, baseline_yaw_body_deg=-90.0):
    """/gnss/raw 的 heading 消息 → 只带航向的 sensor_msgs/Imu（车头方向见 vehicle_yaw）。"""
    yaw = vehicle_yaw(m['heading'], mount_offset_deg, baseline_yaw_body_deg)
    msg = Imu()
    msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
    msg.orientation.x = msg.orientation.y = 0.0
    msg.orientation.z, msg.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    var = math.radians(max(0.1, m['sigma_heading'])) ** 2
    msg.orientation_covariance = [UNKNOWN_VAR, 0.0, 0.0, 0.0, UNKNOWN_VAR, 0.0, 0.0, 0.0, var]
    msg.angular_velocity_covariance = [-1.0] + [0.0] * 8        # 不提供角速度、加速度
    msg.linear_acceleration_covariance = [-1.0] + [0.0] * 8
    return msg


def load_heading_calibration(path=FUSION_CONFIG):
    """从融合标定文件读安装偏差和基线方向；没有文件就用默认值。安装偏差按 heading_mount 取（文件里是
    没标定过的 0 或没写时用实测的 +1.7°），和融合（line_node.load_fusion_config）一致。"""
    try:
        with open(os.path.expanduser(path), encoding='utf-8') as fh:
            cfg = json.load(fh)
    except FileNotFoundError:
        cfg = {}
    return (heading_mount.mount_offset(cfg.get('mount_offset_deg')),
            float(cfg.get('baseline_yaw_body_deg', -90.0)))


class RtkNode(Node):
    def __init__(self, port, baud=921600, ntrip_env=DEFAULT_ENV, serial_factory=None, fusion_config=FUSION_CONFIG,
                 tablet_port=None, bt_channel=None, bt_factory=None, can_channel=None, can_factory=None,
                 usb_device=None, usb_factory=None):
        super().__init__('rtk_node')
        self.port, self.baud = port, baud
        self.serial_factory = serial_factory
        self.pub_raw = self.create_publisher(String, '/gnss/raw', 50)
        self.pub_status = self.create_publisher(String, '/gnss/status', 1)
        self.pub_fix = self.create_publisher(NavSatFix, '/gnss/fix', 10)
        self.pub_heading = self.create_publisher(Imu, '/gnss/heading', 10)
        self.pub_usb_bytes = self.create_publisher(UInt8MultiArray, '/gnss/usb_bytes', 50)
        self.usb_bytes, self.usb_bytes_since, self.usb_bytes_error = bytearray(), None, None
        try:
            self.mount_offset_deg, self.baseline_yaw_body_deg = load_heading_calibration(fusion_config)
        except (OSError, ValueError, TypeError) as exc:
            self.mount_offset_deg, self.baseline_yaw_body_deg = 0.0, -90.0
            self.get_logger().error('读不了标定文件 %s：%s（航向先不扣安装偏差）' % (fusion_config, exc))
        self.stream = Um982Stream()
        # RTK 完好性监测（gnss_integrity，user_rules.RTK_INTEGRITY_*）：同一路接收机字节里的原始观测做载波相位历元差分，
        # 查 RTK 跳没跳；结果写在 /gnss/raw 的主、副天线定位里（integrity），任务层按它决定用不用。出错只记下，不影响定位
        self.integrity, self.integrity_error = RtkIntegrity(), None
        self.stream_lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.ser = None
        self.port_error = None
        self.source = None                  # 正在用的接收机数据：'usb' / 'tablet' / 'bluetooth' / 'can' / 'tablet_usb'，还没收到过为 None
        self.source_rx = {}                 # 每一路最后收到数据的时刻
        self.usb_run_since = None           # USB 线这一段连续出数据从什么时候开始（接管用）
        self.running = True
        self.cors = NtripReload(ntrip_env, lambda env: NtripClient(env, self.gga_report, self.write_corrections))
        # 平板串口转发（tablet_port=None 不监听；0 由系统分配端口，测试用）
        self.tablet, self.tablet_error = None, None
        if tablet_port is not None:
            try:
                self.tablet = TabletSerialServer(tablet_port, on_connect=self.tablet_connected)
            except OSError as exc:          # 端口被占：只用 USB，状态里写明
                self.tablet_error = '%s: %s' % (type(exc).__name__, exc)
                self.get_logger().error('平板串口转发端口 %s 打不开：%s' % (tablet_port, exc))
        # 平板蓝牙转发（bt_channel=None 不开；bt_factory 测试用，给一个不碰 BlueZ 的假服务）
        self.bt = None
        if bt_channel is not None:
            factory = bt_factory or (lambda: BluetoothSerialServer(bt_channel, on_connect=self.bt_connected))
            self.bt = factory()
            if self.bt.error:
                self.get_logger().error('平板蓝牙转发不可用：%s' % self.bt.error)
        # 平板 CAN 转发（can_channel=None 不开；can_factory 测试用）
        self.can = None
        if can_channel is not None:
            self.can = (can_factory or (lambda: CanSerialBridge(can_channel, on_connect=self.can_connected,
                                                                in_use=lambda: self.source == 'can')))()
            if self.can.error:
                self.get_logger().error('平板 CAN 转发暂不可用（会重试）：%s' % self.can.error)
        # 平板 USB 线（usb_device=None 不开；'auto' 建 J17 的虚拟串口再读；别的值当固定节点；usb_factory 测试用）
        self.usb = None
        if usb_device is not None:
            if usb_factory is not None:
                self.usb = usb_factory()
            elif usb_device == USB_AUTO:
                self.usb = TabletUsbSerial(setup=usb_gadget.ensure, on_connect=self.usb_connected)
            else:
                self.usb = TabletUsbSerial(device=usb_device, on_connect=self.usb_connected)
        self.create_timer(0.5, self.publish_status)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        if self.tablet is not None:
            self.tablet_reader = threading.Thread(target=self.bridge_loop, args=(self.tablet, 'tablet'), daemon=True)
            self.tablet_reader.start()
        if self.bt is not None:
            self.bt_reader = threading.Thread(target=self.bridge_loop, args=(self.bt, 'bluetooth'), daemon=True)
            self.bt_reader.start()
        if self.can is not None:
            self.can_reader = threading.Thread(target=self.bridge_loop, args=(self.can, 'can'), daemon=True)
            self.can_reader.start()
        if self.usb is not None:
            self.usb_reader = threading.Thread(target=self.bridge_loop, args=(self.usb, 'tablet_usb'), daemon=True)
            self.usb_reader.start()

    # ---- 串口 ----
    def open_serial(self):
        if self.serial_factory is not None:
            return self.serial_factory()
        import serial
        return serial.Serial(self.port, self.baud, timeout=0.1)

    def read_loop(self):
        # 读线程不能悄悄死掉：任何异常都写进状态（port_error）再重试，app 和日志里看得到
        while self.running:
            watchdog.tick("serial")
            if self.ser is None:
                try:
                    ser = self.open_serial()
                    with self.write_lock:
                        ser.write(ANT2_LOG)
                        self.ser = ser
                    self.port_error = None
                except Exception as exc:        # 串口不存在、没权限、pyserial 没装……
                    self.port_error = '%s: %s' % (type(exc).__name__, exc)
                    time.sleep(2.0)
                    continue
            try:
                data = self.ser.read(4096)
            except Exception as exc:
                # USB 掉线：关掉重开，状态里报出来
                self.port_error = '%s: %s' % (type(exc).__name__, exc)
                with self.write_lock:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    self.ser = None
                continue
            if data:
                try:
                    self.on_serial_data(data, time.monotonic())
                except Exception as exc:        # 解析或发布出了意外：丢掉这一块数据，记下来，接着读
                    self.port_error = 'data: %s: %s' % (type(exc).__name__, exc)
                    self.get_logger().error('处理串口数据出错：%r' % exc)

    # ---- 平板串口转发 ----
    def tablet_connected(self):
        # 单向：车不往平板写。副天线日志（BESTNAVHA）由平板 app 按串口带宽自己补（平板串口 115200，
        # 照 USB 那样固定发 20 Hz 会把串口挤满）；差分由平板自己连 CORS
        self.get_logger().info('平板串口转发已连接：%s' % self.tablet.peer)

    def bt_connected(self):
        self.get_logger().info('平板蓝牙转发已连接：%s' % self.bt.peer)

    def can_connected(self):
        self.get_logger().info('平板 CAN 转发开始收到数据：%s' % self.can.channel)

    def usb_connected(self):
        self.get_logger().info('平板 USB 线开始收到数据：%s' % self.usb.path)

    def bridge_loop(self, bridge, source):
        """平板转来的一路（WiFi 'tablet' / 蓝牙 'bluetooth' / CAN 'can' / USB 线 'tablet_usb'）的读线程。"""
        while self.running:
            watchdog.tick(source)
            try:
                data = bridge.read(4096)
            except Exception as exc:        # 不让读线程悄悄死掉
                self._bridge_error(source, '%s: %s' % (type(exc).__name__, exc))
                time.sleep(0.5)
                continue
            if source == 'tablet_usb':
                self.record_usb(data, time.monotonic())
            if data:
                try:
                    self.on_serial_data(data, time.monotonic(), source)
                except Exception as exc:
                    self._bridge_error(source, 'data: %s: %s' % (type(exc).__name__, exc))
                    self.get_logger().error('处理平板%s数据出错：%r' % (SOURCE_TEXT[source], exc))

    def record_usb(self, data, now):
        """USB 线收到的原始字节原样发到 /gnss/usb_bytes（作业记录存，事后精算用）：攒 USB_BYTES_PERIOD_S 秒或
        USB_BYTES_MAX 字节发一条，读超时（线上没数据）时把攒着的发掉。只是旁路记录：出错只记下原因，不影响定位。"""
        try:
            if data:
                if not self.usb_bytes:
                    self.usb_bytes_since = now
                self.usb_bytes += data
            if self.usb_bytes and (not data or len(self.usb_bytes) >= USB_BYTES_MAX
                                   or now - self.usb_bytes_since >= USB_BYTES_PERIOD_S):
                msg = UInt8MultiArray()
                msg.data = array.array('B', self.usb_bytes)
                self.usb_bytes = bytearray()
                self.pub_usb_bytes.publish(msg)
        except Exception as exc:            # 记录出错不能拖垮读线程
            self.usb_bytes, self.usb_bytes_error = bytearray(), '%s: %s' % (type(exc).__name__, exc)

    def _bridge_error(self, source, text):
        if source == 'bluetooth':
            self.bt.error = text
        elif source == 'can':
            self.can.error = text
        elif source == 'tablet_usb':
            self.usb.error = text
        else:
            self.tablet_error = text

    def on_serial_data(self, data, t_rx, source='usb'):
        # 不能叫 handle：会遮住 rclpy.Node.handle，Node.__init__ 里 `with self.handle:` 就崩了
        with self.stream_lock:
            if source == 'tablet_usb':
                prev = self.source_rx.get(source)
                if prev is None or t_rx - prev > USB_RUN_GAP_S:
                    self.usb_run_since = t_rx
            self.source_rx[source] = t_rx
            if source != self.source:
                last = self.source_rx.get(self.source)
                if last is not None and t_rx - last < SOURCE_HOLD_S and not self.usb_takes_over(source, t_rx):
                    return                  # 另一路正在出数据：两台接收机（或同一台的两个口）不混用
                if self.source is not None:
                    self.get_logger().warning('接收机数据来源 %s → %s' % (self.source, source))
                self.source = source
                self.stream = Um982Stream()     # 换一路：钟差、两天线配对、上一条测量全部重来
                self.integrity = RtkIntegrity()
            messages = self.stream.feed(data, t_rx)
            self._check_integrity(data, messages)
        for m in messages:
            self.pub_raw.publish(String(data=json.dumps(m, allow_nan=False)))
            if m['kind'] == 'fix':
                self.pub_fix.publish(navsat_fix(m, self.stamp(m['t'])))
            elif m['kind'] == 'heading' and heading_valid(m):
                self.pub_heading.publish(heading_imu(m, self.stamp(m['t']), self.mount_offset_deg,
                                                     self.baseline_yaw_body_deg))

    def _check_integrity(self, data, messages):
        """RTK 完好性：喂原始字节、主天线定位和测向；主、副天线定位带上判断（integrity）。要在 stream_lock 里调。"""
        try:
            mon = getattr(self, 'integrity', None)
            if mon is None:
                mon = self.integrity = RtkIntegrity()
            mon.feed_bytes(data)
            for m in messages:
                kind = m.get('kind')
                if kind == 'fix' and m.get('gps_tow_s') is not None:
                    mon.add_fix(m['gps_tow_s'], m.get('lat'), m.get('lon'), m.get('height'), m.get('sol') in INTEGRITY_FIXED)
                elif kind == 'heading':
                    mon.add_heading(m.get('gps_tow_s'), m.get('heading'), heading_valid(m))
            st = mon.status()
            for m in messages:
                if m.get('kind') in ('fix', 'fix2'):
                    m['integrity'] = st
        except Exception as exc:            # 监测出错不能拖垮定位
            self.integrity_error = '%s: %s' % (type(exc).__name__, exc)
            self.integrity = RtkIntegrity()

    def usb_takes_over(self, source, t_rx):
        """USB 线（不丢帧）能不能从正在用的 WiFi / 蓝牙 / CAN 接过来：同一台接收机同一个口的字节，只是换条线；
        换路要重来钟差和两天线配对，所以只在车停着（这一路接收机测的水平速度，1 s 内的）、USB 已连续出数据 1 s 时换。
        要在 stream_lock 里调。"""
        if source != 'tablet_usb' or self.source not in ('tablet', 'bluetooth', 'can'):
            return False
        if self.usb_run_since is None or t_rx - self.usb_run_since < USB_TAKEOVER_S:
            return False
        vel = self.stream.last.get('vel')
        return (vel is not None and t_rx - vel.get('t_rx', -1e9) <= 1.0
                and abs(vel.get('speed', 1e9)) < USB_TAKEOVER_MAX_SPEED_MPS)

    def stamp(self, t_meas):
        """单调时钟的测量时刻 → ROS 时间戳（标准消息的 header 用，和其他节点的时间一致）。"""
        age_ns = int(max(0.0, time.monotonic() - t_meas) * 1e9)
        return Time(nanoseconds=self.get_clock().now().nanoseconds - age_ns).to_msg()

    def gga_report(self):
        with self.stream_lock:
            return self.stream.gga_report()

    def write_corrections(self, data):
        # 车端 CORS 只给 USB 上的接收机；平板转来的几路由平板自己连 CORS（这时车端 CORS 已暂停）
        if self.source in TABLET_SOURCES:
            return
        with self.write_lock:
            if self.ser is not None:
                try:
                    self.ser.write(data)
                except OSError as exc:
                    self.port_error = str(exc)

    # ---- 状态 ----
    def status(self, now=None):
        now = time.monotonic() if now is None else now
        with self.stream_lock:
            st = self.stream.status(now)
            hd = self.stream.last.get('heading')
            rtcm_lines, rtcm_rx = getattr(self.stream, 'rtcm_lines', 0), getattr(self.stream, 'rtcm_rx', None)
            mon = getattr(self, 'integrity', None)
            integrity = dict(mon.status() if mon is not None else {}, error=getattr(self, 'integrity_error', None))
        if st.get('heading') is not None:
            # 双天线测出的车头方向（ENU 度，已扣安装偏差）：只在测向有效时给，无效时的数不能拿来显示
            ok = st['heading'].get('valid') and hd is not None and heading_valid(hd)
            st['heading']['yaw_deg'] = round(math.degrees(vehicle_yaw(
                hd['heading'], self.mount_offset_deg, self.baseline_yaw_body_deg)), 2) if ok else None
        tablet = self.tablet.status() if self.tablet is not None else None
        bt = self.bt.status() if self.bt is not None else None
        can = self.can.status() if self.can is not None else None
        usb = self.usb.status() if getattr(self, 'usb', None) is not None else None
        if self.source=='can' and can is not None:
            # CAN 在拼包层先做 CRC；继续计入原有诊断总数，坏包不会因前置过滤而被隐藏。
            st['crc_errors']+=can.get('crc_errors',0)
        st['source'] = self.source
        if self.source == 'tablet':
            st['port_open'] = bool(tablet and tablet['connected'])
            st['port_error'] = None if st['port_open'] else 'tablet disconnected'
        elif self.source == 'bluetooth':
            st['port_open'] = bool(bt and bt['connected'])
            st['port_error'] = None if st['port_open'] else 'bluetooth disconnected'
        elif self.source == 'can':
            st['port_open'] = bool(can and can['connected'])
            st['port_error'] = None if st['port_open'] else 'can silent'
        elif self.source == 'tablet_usb':
            st['port_open'] = bool(usb and usb['connected'])
            st['port_error'] = None if st['port_open'] else 'usb cable silent'
        else:
            st['port_open'] = self.ser is not None
            st['port_error'] = self.port_error
        st['usb'] = dict(open=self.ser is not None, error=self.port_error)
        st['tablet'] = dict(listening=tablet is not None, error=self.tablet_error,
                            **(tablet or dict(port=None, connected=False, peer=None)))
        st['bluetooth'] = dict(listening=bt is not None,
                               **(bt or dict(channel=None, registered=False, connected=False, peer=None, error=None)))
        st['can'] = dict(listening=can is not None,
                         **(can or dict(channel=None, open=False, connected=False, peer=None, frames=0, gaps=0,
                                        bytes_in=0, acks=0, error=None)))
        st['tablet_usb'] = dict(listening=usb is not None,
                                **(usb or dict(device=None, open=False, connected=False, peer=None, udc=None, opens=0,
                                               hangups=0, bytes_in=0, error=None)))
        # 原始字节旁路记录（/gnss/usb_bytes）出的错；平板经 USB 线插进来的 CORS 改正数行（$RTCM3）：正用 USB 这一路时才数
        st['tablet_usb']['raw_error'] = getattr(self, 'usb_bytes_error', None)
        st['tablet_usb']['rtcm_lines'] = rtcm_lines if self.source == 'tablet_usb' else 0
        st['tablet_usb']['rtcm_age_s'] = (round(now - rtcm_rx, 1) if self.source == 'tablet_usb' and rtcm_rx is not None
                                          else None)
        if self.cors.client is not None:
            n = self.cors.client.status()
            st['ntrip'] = dict(configured=True, connected=n['connected'], mount=n['mount'],
                               bytes=n['bytes'], rtcm_types=n['rtcm_types'], error=n['error'],
                               age_s=None if n['last_rx'] is None else round(now - n['last_rx'], 1))
        else:
            st['ntrip'] = dict(configured=self.cors.configured, connected=False, error=self.cors.error)
        st['ntrip']['enabled'] = self.cors.enabled
        st['ntrip']['config_revision'] = self.cors.applied_revision
        st['ntrip']['config_error'] = self.cors.error
        st['ntrip']['paused'] = self.cors.paused
        st['integrity'] = integrity
        return st

    def sync_cors(self):
        """数据来自平板（WiFi、蓝牙、CAN 或 USB 线）时暂停车端 CORS（平板自己连），换回车上串口（或还没数据）时恢复。"""
        if self.source in TABLET_SOURCES:
            self.cors.pause('tablet')
        else:
            self.cors.resume()

    def publish_status(self):
        self.sync_cors()
        self.cors.poll()
        self.pub_status.publish(String(data=json.dumps(self.status(), allow_nan=False)))

    def shutdown(self):
        self.running = False
        self.cors.stop()
        if self.tablet is not None:
            self.tablet.close()
        if self.bt is not None:
            self.bt.close()
        if self.can is not None:
            self.can.close()
        if self.usb is not None:
            self.usb.close()


def main():
    selection = position_mode.current()
    if selection.source in position_mode.STATION_MODES:
        # 全站仪定位（user_rules.POSITION_SOURCE，2026-11-29 用户「不用卫星，用全站仪」）：rtk 服务改跑全站仪节点，
        # 部署脚本、服务名不变；卫星接收机、NTRIP 都不开
        import total_station_node
        return total_station_node.main(selection)
    p = argparse.ArgumentParser(description='UM982 RTK 节点')
    p.add_argument('--port', default=os.environ.get('RK3588_RTK_PORT', DEFAULT_PORT))
    p.add_argument('--baud', type=int, default=921600)
    p.add_argument('--ntrip-env', default=os.environ.get('RK3588_NTRIP_ENV', DEFAULT_ENV))
    p.add_argument('--tablet-port', type=int, default=int(os.environ.get('RK3588_RTK_TABLET_PORT', TABLET_PORT)),
                   help='平板串口转发的 TCP 端口，0 不监听')
    p.add_argument('--bt-channel', type=int, default=int(os.environ.get('RK3588_RTK_BT_CHANNEL', BT_CHANNEL)),
                   help='平板蓝牙转发的 RFCOMM 通道，0 不开')
    p.add_argument('--can-channel', default=os.environ.get('RK3588_RTK_CAN_CHANNEL', CAN_CHANNEL),
                   help='收平板 CAN 转发的接口（500 kbit/s，与驱动器同一条总线），空字符串不收')
    p.add_argument('--usb-direct', default=os.environ.get('RK3588_RTK_USB_DIRECT', USB_AUTO),
                   help='平板 USB 线：auto 在 J17 建 USB 虚拟串口并读（默认，要 root），/dev/ttyGSN 只读这个节点，空字符串不开')
    argv = __import__('sys').argv[1:]
    args = p.parse_args(argv[:argv.index('--ros-args')] if '--ros-args' in argv else argv)
    rclpy.init()
    node = RtkNode(args.port, args.baud, args.ntrip_env, tablet_port=args.tablet_port or None,
                   bt_channel=args.bt_channel or None, can_channel=args.can_channel or None,
                   usb_device=args.usb_direct or None)
    watchdog.start("ros", "serial", *(("tablet",) if node.tablet is not None else ()),
                   *(("bluetooth",) if node.bt is not None else ()), *(("can",) if node.can is not None else ()),
                   *(("tablet_usb",) if node.usb is not None else ()))
    node.create_timer(0.5, selection.check)
    node.create_timer(0.5, lambda: watchdog.tick("ros"))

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
    position_mode.run(main)
