#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""平板 app 与车之间的连接层(纯 Python 标准库,不依赖 ROS)。

radar_web_server.py 用它给平板 app 提供两样东西:

1. ``/ws`` WebSocket 长连接(RFC 6455,标准库实现,板端不用装新包)
   - 车 -> 平板:``hello``(车体尺寸、手动档位、直行参数)一次,之后 ``tel`` 遥测 10Hz;
   - 平板 -> 车:摇杆、IMU 直行、急停/复位、直线 / 路线 / 场地作业、切换 WiFi 方式、ping;
   - 连接断开或摇杆心跳超时,车端自己停车,不依赖平板。
2. UDP 广播 ``DISCOVERY_PORT``,app 在路由器 WiFi 或车载热点下都能自动找到车。

协议字段见 docs/APP_PROTOCOL.md。这里只做编码、校验和几何换算,
真正的运动指令仍走 MotionClient / ManualDriveLatch / MotionAuthority 那一套。
"""
import base64
import hashlib
import json
import math
import struct
import threading

from heading_hold import HoldConfig
from position_mode import MODES as POSITION_MODES, STATION_MODES

STRAIGHT = HoldConfig()     # IMU 定向直行的参数（hello 里告诉 app）

PROTOCOL_VERSION = 1
DISCOVERY_PORT = 48620
DISCOVERY_MAGIC = 'rk3588-follow'      # 早期名字，平板 app 按它认车，不改
WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

OP_CONT, OP_TEXT, OP_BINARY, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA


# =============================================================================
# WebSocket(服务端)
# =============================================================================

def accept_key(key):
    """Sec-WebSocket-Key -> Sec-WebSocket-Accept。

    >>> accept_key('dGhlIHNhbXBsZSBub25jZQ==')
    's3pPLMBiTxaQ9kYGzzhZRbK+xOo='
    """
    digest = hashlib.sha1((key.strip() + WS_GUID).encode('ascii')).digest()
    return base64.b64encode(digest).decode('ascii')


class WebSocketClosed(Exception):
    pass


class WebSocket:
    """已完成握手的一条连接。send_* 线程安全;recv 只能在一个线程里调用。"""

    def __init__(self, rfile, wfile, max_message=65536):
        self.rfile, self.wfile = rfile, wfile
        self.max_message = max_message
        self._send_lock = threading.Lock()
        self.closed = False

    # ---- 发送 ----
    def _send(self, opcode, payload):
        if self.closed and opcode != OP_CLOSE:
            raise WebSocketClosed()
        n = len(payload)
        if n < 126:
            header = struct.pack('!BB', 0x80 | opcode, n)
        elif n < 65536:
            header = struct.pack('!BBH', 0x80 | opcode, 126, n)
        else:
            header = struct.pack('!BBQ', 0x80 | opcode, 127, n)
        with self._send_lock:
            try:
                self.wfile.write(header + payload)
                self.wfile.flush()
            except (OSError, ValueError) as exc:
                self.closed = True
                raise WebSocketClosed() from exc

    def send_text(self, text):
        self._send(OP_TEXT, text.encode('utf-8'))

    def send_json(self, obj):
        self.send_text(json.dumps(obj, ensure_ascii=False, separators=(',', ':'),
                                  allow_nan=False))

    def close(self, code=1000):
        if self.closed:
            return
        self.closed = True
        try:
            self._send(OP_CLOSE, struct.pack('!H', code))
        except WebSocketClosed:
            pass

    # ---- 接收 ----
    def _read_exact(self, n):
        data = b''
        while len(data) < n:
            chunk = self.rfile.read(n - len(data))
            if not chunk:
                raise WebSocketClosed()
            data += chunk
        return data

    def _read_frame(self):
        b0, b1 = self._read_exact(2)
        fin, opcode = bool(b0 & 0x80), b0 & 0x0F
        masked, n = bool(b1 & 0x80), b1 & 0x7F
        if n == 126:
            n = struct.unpack('!H', self._read_exact(2))[0]
        elif n == 127:
            n = struct.unpack('!Q', self._read_exact(8))[0]
        if n > self.max_message:
            self.close(1009)
            raise WebSocketClosed()
        mask = self._read_exact(4) if masked else None
        payload = self._read_exact(n) if n else b''
        if mask:
            payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        return fin, opcode, payload

    def recv(self):
        """返回下一条完整的文本(str)或二进制(bytes)消息;对端关闭时抛 WebSocketClosed。"""
        parts, kind = [], None
        while True:
            fin, opcode, payload = self._read_frame()
            if opcode == OP_PING:
                self._send(OP_PONG, payload)
                continue
            if opcode == OP_PONG:
                continue
            if opcode == OP_CLOSE:
                self.close()
                raise WebSocketClosed()
            if opcode in (OP_TEXT, OP_BINARY):
                parts, kind = [payload], opcode
            elif opcode == OP_CONT and kind is not None:
                parts.append(payload)
            else:
                self.close(1002)
                raise WebSocketClosed()
            if sum(len(p) for p in parts) > self.max_message:
                self.close(1009)
                raise WebSocketClosed()
            if fin:
                data = b''.join(parts)
                return data.decode('utf-8') if kind == OP_TEXT else data


def client_frame(opcode, payload, mask=b'\x01\x02\x03\x04', fin=True):
    """按客户端格式(带掩码)编一帧,给测试和演示客户端用。"""
    n = len(payload)
    b0 = (0x80 if fin else 0) | opcode
    if n < 126:
        header = struct.pack('!BB', b0, 0x80 | n)
    elif n < 65536:
        header = struct.pack('!BBH', b0, 0x80 | 126, n)
    else:
        header = struct.pack('!BBQ', b0, 0x80 | 127, n)
    body = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    return header + mask + body


# =============================================================================
# 手机 -> 车:指令校验
# =============================================================================

SPEED_TIERS = ('low', 'med', 'high')
# line 只剩 stop（停止任何任务）；A→B 定点画线的 mark / start / clear 2026-11-22 删了（App 不发）
LINE_ACTIONS = ('stop',)
# orient：单天线定车头（车往前直走约半米，按行驶轨迹定出车头后停下，line_mission._begin_orient）
# track_lag：手动改走向滞后上限 max_deg（度，user_rules.TRACK_LAG_MANUAL_*；车存盘，没作业马上生效、作业中等结束）
# pump_timing：水泵提前开 lead_s、推迟关 lag_s（秒，0–PUMP_TIMING_MAX_S；车存盘，马上生效，user_rules.PUMP_*）
ROUTE_ACTIONS = ('set', 'start', 'start_current', 'clear', 'pause', 'preview', 'resume', 'rework', 'field_start', 'imu_hold', 'end', 'speed',
                 'orient', 'track_lag', 'pump_timing')
TRACK_LAG_LIMITS_DEG = (0.1, 1.0)      # 同 user_rules.TRACK_LAG_MANUAL_MIN_DEG / MAX_DEG（这里不 clamp，超出直接拒绝）
START_ENDS = ('auto', 'first', 'last')
PUMP_TIMING_MAX_S = 3.0                 # 同 user_rules.PUMP_TIMING_MAX_S（超出直接拒绝）   # 同 route_plan.START_ENDS：开始作业开放路线从哪头画（app 开始确认框里选）
STRAIGHT_ACTIONS = ('go', 'stop')
NETWORK_MODES = ('hotspot', 'client')     # 车自己发热点 / 连现场 WiFi（car_network.py）
# 全站仪 LN-160（ln160_node.py）：搜索 / 连接并记住 / 断开 / 重新配对 / 发一条 LN 指令 / 按住转动 /
# 开始跟踪 / 刷新 / 保存参数（后三个是照 LaserLevelControl 排好的一串指令）/ 设站（station，见 ln160_station）
LN160_OPS = ('scan', 'connect', 'disconnect', 'repair', 'send', 'jog', 'track', 'refresh', 'settings', 'station')
# 设站操作：仪器即原点 / 手工设站 / 填控制点 / 清控制点 / 采控制点 / 取消采集 / 应用 A/B 设站
LN160_STATION_ACTIONS = ('origin', 'manual', 'known', 'clear_point', 'capture', 'cancel', 'apply')
LN160_STATION_FIELDS = {'manual': ('east', 'north', 'elevation', 'zero_azimuth_deg'),
                        'known': ('east', 'north', 'z', 'prism_height')}
RTK_STALE_S = 2.0      # /gnss/status 2 Hz
LINE_STALE_S = 1.5     # /line/status 5 Hz


# App「驱动器参数」四项（oid_link.TUNING_FIELDS）：null = 不下发 / 用默认
DRIVER_TUNE_FIELDS = ('max_current_a', 'config_table', 'accel_mps2', 'decel_mps2')


class CommandError(ValueError):
    pass


def _finite(value, name, lo, hi):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CommandError(name + ' 必须是数字')
    value = float(value)
    if not math.isfinite(value):
        raise CommandError(name + ' 必须是有限数值')
    return max(lo, min(hi, value))


def _route_distance(value, name, lo, hi):
    # Unlike joystick normalization, a requested repair interval must never be clamped.
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
        raise CommandError('%s 必须是 %g–%g 内的有限数值' % (name, lo, hi))
    return float(value)


def parse_command(text):
    """把一条上行文本解析成已校验的指令 dict;不认识或不合法时抛 CommandError。"""
    try:
        msg = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise CommandError('不是合法 JSON') from exc
    if not isinstance(msg, dict):
        raise CommandError('指令必须是 JSON 对象')
    kind = msg.get('type')
    out = {'type': kind}
    if 'id' in msg:
        out['id'] = str(msg['id'])[:32]
    if kind == 'drive':
        out['throttle'] = _finite(msg.get('throttle', 0.0), 'throttle', -1.0, 1.0)
        out['steer'] = _finite(msg.get('steer', 0.0), 'steer', -1.0, 1.0)
        tier = msg.get('tier', 'med')
        out['tier'] = tier if tier in SPEED_TIERS else 'med'
        seq = msg.get('seq')
        out['seq'] = int(seq) if isinstance(seq, int) and not isinstance(seq, bool) else None
    elif kind == 'push':
        if type(msg.get('enabled')) is not bool:
            raise CommandError('push.enabled 必须是布尔值')
        out['enabled'] = msg['enabled']
    elif kind == 'tilt':
        if type(msg.get('enabled')) is not bool:
            raise CommandError('tilt.enabled 必须是布尔值')
        out['enabled'] = msg['enabled']
    elif kind == 'imu_zero':
        if not out.get('id'):
            raise CommandError('imu_zero 必须带指令 id')
        action = msg.get('action')
        if action is not None:
            if action not in ('start', 'stop'):
                raise CommandError('imu_zero.action 必须是 start 或 stop')
            out['action'] = action
    elif kind == 'driver_tune':
        # 四项都要带（整份覆盖）；范围、上限由驱动节点按 oid.yaml 检查，结果看遥测 drivers.result（按 id）
        if not out.get('id'):
            raise CommandError('驱动器参数必须带指令 id')
        for name in DRIVER_TUNE_FIELDS:
            if name not in msg:
                raise CommandError('驱动器参数缺 ' + name)
            value = msg[name]
            if value is None:
                out[name] = None
            elif name == 'config_table':
                if type(value) is not int:
                    raise CommandError('config_table 必须是整数或 null')
                out[name] = value
            elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise CommandError(name + ' 必须是有限数值或 null')
            else:
                out[name] = float(value)
    elif kind == 'position_mode':
        if not out.get('id') or msg.get('source') not in POSITION_MODES:
            raise CommandError('定位模式需要指令 id 和有效来源')
        out['source'] = msg['source']
    elif kind == 'imu_source':
        if not out.get('id'):
            raise CommandError('IMU 切换必须带指令 id')
        if msg.get('source') not in ('hda536t','imu762'):
            raise CommandError('不支持的 IMU 来源')
        out['source'] = msg['source']
    elif kind == 'pump':
        from pump_control import validate_command
        try:
            out.update(validate_command(msg))
        except ValueError as exc:
            raise CommandError(str(exc)) from exc
    elif kind == 'straight':
        # IMU 定向直行：app 点开始后每 50 ms 发一次 go（同一个 run），点停止发 stop；车速、方向由车端定（heading_hold）
        action = msg.get('action')
        if action not in STRAIGHT_ACTIONS:
            raise CommandError('straight.action 必须是 ' + '/'.join(STRAIGHT_ACTIONS))
        out['action'] = action
        run = msg.get('run')
        if isinstance(run, bool) or not isinstance(run, int) or not 0 <= run < 2 ** 31:
            raise CommandError('straight.run 必须是作业编号')
        out['run'] = run
        seq = msg.get('seq')
        out['seq'] = int(seq) if isinstance(seq, int) and not isinstance(seq, bool) else None
    elif kind == 'ping':
        out['t'] = msg.get('t')
    elif kind == 'network':
        # 切换车的 WiFi 方式：hotspot 车自己发热点、client 连存着的 WiFi；车停着、没作业才切（radar_web_server 判断）
        mode = msg.get('mode')
        if mode not in NETWORK_MODES:
            raise CommandError('network.mode 必须是 ' + '/'.join(NETWORK_MODES))
        out['mode'] = mode
    elif kind == 'ln160':
        # 全站仪：App → 网页服务 → /ln160/command → ln160 节点 → 车载蓝牙 SPP → LN-160。
        # ack 只表示已转发；指令执行结果看遥测 ln160.results（按 id）。
        op = msg.get('op')
        if op not in LN160_OPS:
            raise CommandError('ln160.op 必须是 ' + '/'.join(LN160_OPS))
        out['op'] = op
        if op == 'connect':
            from ln160_link import normalize_address
            try:
                out['address'] = normalize_address(msg.get('address'))
            except ValueError as exc:
                raise CommandError(str(exc)) from exc
            name = msg.get('name')
            out['name'] = name[:64] if isinstance(name, str) else ''
        elif op == 'send':
            from ln160 import validate_send
            try:
                out['cmd'], out['params'] = validate_send(msg.get('cmd'), msg.get('params'))
            except ValueError as exc:
                raise CommandError(str(exc)) from exc
        elif op == 'jog':
            for axis in ('h', 'v'):
                value = msg.get(axis, 0)
                if type(value) is not int or not -12 <= value <= 12:
                    raise CommandError('ln160.jog.%s 必须是 -12–12 的整数' % axis)
                out[axis] = value
        elif op == 'settings':
            from ln160 import validate_settings
            try:
                out['settings'] = validate_settings(msg.get('settings'))
            except ValueError as exc:
                raise CommandError(str(exc)) from exc
        elif op == 'station':
            action = msg.get('action')
            if action not in LN160_STATION_ACTIONS:
                raise CommandError('ln160.station.action 必须是 ' + '/'.join(LN160_STATION_ACTIONS))
            out['action'] = action
            if action in ('known', 'clear_point', 'capture'):
                if msg.get('point') not in ('A', 'B', 'C'):
                    raise CommandError('ln160.station.point 必须是 A/B/C')
                out['point'] = msg['point']
            for key in LN160_STATION_FIELDS.get(action, ()):
                value = msg.get(key)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise CommandError('ln160.station.%s 必须是有限数' % key)
                out[key] = float(value)
    elif kind == 'line':
        action = msg.get('action')
        if action not in LINE_ACTIONS:
            raise CommandError('line.action 必须是 ' + '/'.join(LINE_ACTIONS))
        out['action'] = action
    elif kind == 'route':
        action = msg.get('action')
        if action not in ROUTE_ACTIONS:
            raise CommandError('route.action 必须是 ' + '/'.join(ROUTE_ACTIONS))
        out['action'] = action
        if action == 'track_lag':
            if not isinstance(msg.get('id'), str) or not 1 <= len(msg['id']) <= 32:
                raise CommandError('改滞后上限需要有效指令 id')
            lo, hi = TRACK_LAG_LIMITS_DEG
            out['max_deg'] = _route_distance(msg.get('max_deg'), 'max_deg', lo, hi)
        if action == 'pump_timing':
            if not isinstance(msg.get('id'), str) or not 1 <= len(msg['id']) <= 32:
                raise CommandError('改水泵开关时机需要有效指令 id')
            for key in ('lead_s', 'lag_s'):
                out[key] = _route_distance(msg.get(key), key, 0.0, PUMP_TIMING_MAX_S)
        if action=='field_start':
            token=msg.get('preview_token')
            if not isinstance(token,str) or not 1<=len(token)<=80:raise CommandError('缺少规划标识')
            if not isinstance(msg.get('allow_outside',False),bool):raise CommandError('越界确认格式错误')
            out.update(preview_token=token,allow_outside=msg.get('allow_outside',False))
        if action in ('pause', 'preview', 'resume', 'rework', 'imu_hold', 'end', 'speed'):
            if 'allow_outside' in msg:
                if type(msg['allow_outside']) is not bool:raise CommandError('越界确认格式错误')
                out['allow_outside']=msg['allow_outside']
            rev = msg.get('route_rev')
            if isinstance(rev, bool) or not isinstance(rev, int) or rev < 0:
                raise CommandError('route_rev 必须是路线版本号')
            out['route_rev'] = rev
            for key in ('job_id', 'preview_token'):
                if key in msg:
                    value = msg[key]
                    if not isinstance(value, str) or not 1 <= len(value) <= 80:
                        raise CommandError(key + ' 格式无效')
                    out[key] = value
            if action in ('pause', 'imu_hold', 'end', 'speed') and 'job_id' not in out:
                raise CommandError('当前任务操作需要 job_id')
            if action == 'speed':
                out['cruise'] = _route_distance(msg.get('cruise'), 'cruise', .1, 1.0)
                if not isinstance(msg.get('id'),str) or not 1<=len(msg['id'])<=32:
                    raise CommandError('调速需要有效指令 id')
            if action == 'imu_hold' and not out.get('id'):
                raise CommandError('IMU 测试需要指令 id')
            if action in ('resume', 'rework') and 'preview_token' not in out:
                raise CommandError('请先预览接入路径')
            if action == 'preview':
                operation = msg.get('operation')
                if operation not in ('resume', 'rework'):
                    raise CommandError('operation 必须是 resume 或 rework')
                out['operation'] = operation
                if operation == 'resume':
                    if 'job_id' not in out:
                        raise CommandError('续画需要 job_id')
                    out['overlap_m'] = _route_distance(msg.get('overlap_m', 0), 'overlap_m', 0, 0.5)
                else:
                    if 'element_id' in msg:
                        if 'element' in msg:
                            raise CommandError('不能同时指定普通路线和场地补画编号')
                        ident, index = msg['element_id'], msg.get('edge_index')
                        if not isinstance(ident, str) or not 1 <= len(ident) <= 100:
                            raise CommandError('element_id 必须是原场地图形编号')
                        if index is not None and (type(index) is not int or not 0 <= index < 400):
                            raise CommandError('edge_index 必须是原图形边编号或 null')
                        if 'job_id' not in out:
                            raise CommandError('场地补画需要 job_id')
                        out.update(element_id=ident, edge_index=index)
                    else:
                        element = msg.get('element')
                        if isinstance(element, bool) or not isinstance(element, int) or not 0 <= element < 20000:
                            raise CommandError('element 必须是线段编号')
                        out['element'] = element
                    for key in ('from_m', 'to_m'):
                        out[key] = _route_distance(msg.get(key), key, 0, 1000000)
                    if out['to_m'] - out['from_m'] < 0.2:
                        raise CommandError('补画范围至少 0.2 m')
        if action == 'set' and 'route' not in msg:
            raise CommandError('route.set 需要 route')
        if 'nozzle' in msg and (action in ('start', 'start_current') or
                                (action == 'preview' and out.get('operation') == 'rework' and 'element' in out)):
            # app 的「对准点」（水泵）：后轴中点前 forward、右 right，m；连线路线、圆的作业和补画都按它压线。不给时用
            # 共享配置的水泵（drive.nozzle_x_m、drive.nozzle_right_m）。超出车身附近不夹紧、直接拒绝（夹紧会悄悄换一个点）
            n = msg['nozzle']
            if not isinstance(n, dict) or set(n) != {'forward', 'right'}:
                raise CommandError('nozzle 必须是 {forward, right}')
            for key, limit in (('forward', 1.5), ('right', 1.0)):
                v = n[key]
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > limit:
                    raise CommandError('nozzle.%s 必须在 ±%g m 以内' % (key, limit))
            out['nozzle'] = {'forward': float(n['forward']), 'right': float(n['right'])}
        if 'start_end' in msg:
            # 开放路线从哪头开始（2026-11-29）：auto 车端按接入用时挑，first / last 从第 1 个 / 最后一个点开始；只有开始作业带
            if action != 'start_current':
                raise CommandError('start_end 只用于开始作业（start_current）')
            if msg['start_end'] not in START_ENDS:
                raise CommandError('start_end 必须是 ' + '/'.join(START_ENDS))
            out['start_end'] = msg['start_end']
        if action in ('set', 'start', 'start_current') and 'route' in msg:
            import route_plan   # 结构和取值范围在这里挡住；画得成画不成由 line_node 判断
            try:
                out['route'] = route_plan.parse_spec(msg['route']).to_dict(digits=4)
            except ValueError as exc:
                raise CommandError('route: ' + str(exc)) from exc
    elif kind == 'view':
        # 平板地图上正在看的图纸（导入文件、还没应用到车）或 null；只给车载屏幕跟着显示，不改车上存的路线
        f = msg.get('file')
        if f is None:
            out['file'] = None
        elif isinstance(f, dict):
            import route_plan
            try:
                route = route_plan.parse_spec(f.get('route')).to_dict(digits=4)
            except ValueError as exc:
                raise CommandError('view.file.route: ' + str(exc)) from exc
            origin = f.get('origin')
            if origin is not None:
                if not isinstance(origin, (list, tuple)) or len(origin) != 2:
                    raise CommandError('view.file.origin 必须是 [纬度, 经度] 或 null')
                origin = [_finite(origin[0], 'origin', -1e9, 1e9), _finite(origin[1], 'origin', -1e9, 1e9)]
                if abs(origin[0]) > 90.0 or abs(origin[1]) > 180.0:
                    raise CommandError('view.file.origin 经纬度超出范围')     # 不夹到范围里，错的原点不显示
            out['file'] = {'name': str(f.get('name') or '')[:64], 'route': route, 'origin': origin}
            if 'control_points' in f:
                controls = f['control_points']
                if not isinstance(controls, list) or not 2 <= len(controls) <= 400:
                    raise CommandError('view.file.control_points 至少 2 个，最多 400 个')
                points = []
                for point in controls:
                    if not isinstance(point, (list, tuple)) or len(point) != 2:
                        raise CommandError('control_points 每个点必须是 [东, 北]')
                    pair = [_finite(v, 'control_points', -math.inf, math.inf) for v in point]
                    if any(abs(v) > 1000 for v in pair):
                        raise CommandError('control_points 坐标超出 ±1000 m')
                    points.append(pair)
                out['file']['control_points'] = points
        else:
            raise CommandError('view.file 必须是对象或 null')
    elif kind not in ('estop', 'reset'):
        raise CommandError('未知指令类型: ' + str(kind)[:32])
    return out


# 摇杆死区：比例小于它当 0。app 自己有死区，固定发 high、行程线性换成指令（刚出死区约 0.04，
# 选的最高速比最快档低时油门按比例缩），这里只挡数值噪声
STICK_DEADBAND = 0.02


# 手动摇杆打满时原地转的角速度（rad/s）：与路线原地转（车型配置 pivot_rate_rad_s）分开，路线原地转再调时手动手感不变
MANUAL_PIVOT_RATE_RAD_S = 0.8


def resolve_stick(throttle, steer, tier, tiers_mps, reverse_scale, geometry):
    """摇杆 (-1..1, -1..1) + 速度档 -> (vx, wz, 前轮转角度数)。Gen5 差速车（两后轮差速、前面万向轮）：
    摇杆打横就原地转，没有前轮转角（返回 0°）。速度上限、倒车折扣由车端按共享配置换算，手机只报比例。

    角速度上限 = 手动原地转角速度（不超过车型的原地转向角速度）× 本档车速 / 最快档车速，慢档转得也慢；前进时同一比例的角速度，
    车速越快弯越大。倒车时往左打是车尾往左（与方向盘一样的手感），所以角速度反号。
    """
    throttle = max(-1.0, min(1.0, float(throttle)))
    steer = max(-1.0, min(1.0, float(steer)))
    moving = abs(throttle) >= STICK_DEADBAND
    if not moving and abs(steer) < STICK_DEADBAND:
        return 0.0, 0.0, 0.0
    base = tiers_mps.get(tier, tiers_mps['med'])
    vx = throttle * base * (reverse_scale if throttle < 0 else 1.0) if moving else 0.0
    wz = steer * min(geometry.pivot_rate_rad_s, MANUAL_PIVOT_RATE_RAD_S) * base / max(tiers_mps.values())
    if vx < 0:
        wz = -wz
    return round(vx, 4), round(wz, 4), 0.0


# =============================================================================
# 车 -> 手机:遥测
# =============================================================================

def _num(value, digits=2):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return round(float(value), digits)


def build_hello(profile, *, name, session=None, network=None):
    g, drive = profile['geometry'], profile['drive']
    return {
        'type': 'hello', 'v': PROTOCOL_VERSION, 'name': name, 'session': session,
        'car': {
            'front_m': g['front_m'], 'rear_m': g['rear_m'], 'half_width_m': g['half_width_m'],
            'wheelbase_m': g['wheelbase_m'], 'track_m': g['track_m'],
            'max_steer_deg': round(math.degrees(g['max_steer_rad']), 1),
            'min_turn_radius_m': round(drive['min_radius_m'], 3),
            # 差速车能原地转，没有前轮转角；nozzle_x_m / nozzle_right_m 是水泵（差速车作业的压线点）在后轴前、车中线右多少米
            'drive': drive['type'], 'nozzle_x_m': drive['nozzle_x_m'], 'nozzle_right_m': drive.get('nozzle_right_m', 0.0),
        },
        'speed_tiers': {k: profile['manual'][k + '_mps'] for k in SPEED_TIERS},
        # IMU 定向直行（只用 IMU 偏航，不用 RTK）：固定车速、目标精度、偏差超过 abort_deg 停车
        'straight': {'speed_mps': STRAIGHT.speed, 'tolerance_deg': STRAIGHT.tolerance_deg,
                     'abort_deg': STRAIGHT.abort_deg},
        # 车热点（car_network.CarNetwork.hotspot_info）：名字、密码、车的地址，app 帮平板连上；旧车端没有为 None
        'network': _hello_network(network),
    }


def _hello_network(n):
    if not isinstance(n, dict) or not n.get('hotspot_ssid'):
        return None
    return {'hotspot_ssid': str(n['hotspot_ssid'])[:32], 'hotspot_psk': str(n.get('hotspot_psk') or '')[:63],
            'hotspot_ip': n.get('hotspot_ip')}


def network_switch_blocker(snap, now):
    """切换车的 WiFi 方式前的检查：切换要断网 10–30 s，只在车停着、没有作业、没在手动开时切。可以切返回 None。"""
    motion = snap.get('motion') or {}
    mode = motion.get('mode')
    if mode in ('NAVIGATION', 'MANUAL', 'FOLLOW'):
        return '车在行驶（%s），停下再切' % mode
    ln = _fresh(snap.get('line'), now, LINE_STALE_S)
    if ln is not None and ln.get('phase') not in (None, 'IDLE'):
        return '有作业在进行，先结束或暂停作业'
    straight = snap.get('straight') or {}
    if straight.get('state') == 'running':
        return 'IMU 直行中，先停下'
    vel = ((snap.get('wheeltec') or {}).get('telemetry') or {}).get('velocity') or [None]
    v = _num(vel[0])
    if v is not None and abs(v) > 0.05:
        return '车还在动，停稳再切'
    return None


LN160_KEYS = ('state', 'error', 'bluetooth', 'bluetooth_error', 'target', 'enabled', 'scanning', 'devices',
              'connected_s', 'retry_in_s', 'reconnects', 'stream', 'hz', 'model', 'serial', 'battery',
              'battery_age_s', 'lights', 'busy', 'queued', 'restarts', 'bad_frames', 'rx_age_s',
              'settings', 'settings_save', 'last_valid', 'jog', 'jog_blocked',
              # 设站（ln160_station.StationManager.status）：模式、有效与否和原因、设站值、断开记录、控制点和采集、计算结果
              'station')
LN160_MFILD_KEYS = ('distance_m', 'v_deg', 'h_deg', 'layout', 'tracking', 'rotation', 'tilt', 'leveling',
                    'average', 'v_status', 'errors', 'error_text', 'local', 'age_s', 'quality', 'quality_text',
                    'height_m')


def ln160_telemetry(s, now):
    """ln160 节点的 /ln160/status → 遥测 ln160（全站仪页）。车端没有这个节点时 None（不带这一项，
    App 显示车端版本不支持）；节点 3 s 没更新报 state=node_down。日志只带最近 12 条，结果 6 条。"""
    if not isinstance(s, dict):
        return None
    if _fresh(s, now, 3.0) is None:
        return {'state': 'node_down'}
    out = {k: s.get(k) for k in LN160_KEYS if k in s}
    fw = s.get('firmware')
    if isinstance(fw, list):
        # ONUMB 第 3 个起是各模块固件版本；App 只显示第一个（同 LaserLevelControl）
        first = next((str(x) for x in fw if isinstance(x, str) and x.strip()), None)
        if first:
            out['firmware'] = first[:40]
    m = s.get('mfild')
    if isinstance(m, dict):
        out['mfild'] = {k: m.get(k) for k in LN160_MFILD_KEYS if k in m}
    for key, n in (('results', 6), ('log', 12)):
        items = s.get(key)
        if isinstance(items, list):
            out[key] = [i for i in items if isinstance(i, dict)][-n:]
    return out


def network_telemetry(n):
    """car_network.CarNetwork.status() → 遥测 network；没有时 None（不带这一项）。"""
    if not isinstance(n, dict):
        return None
    mode = n.get('mode') if n.get('mode') in NETWORK_MODES else None
    out = {'mode': mode, 'ssid': n.get('ssid'), 'hotspot_ssid': n.get('hotspot_ssid'),
           'hotspot_ip': n.get('hotspot_ip'), 'busy': bool(n.get('busy')), 'error': n.get('error')}
    if n.get('revert_to') in NETWORK_MODES:
        out['revert_to'] = n['revert_to']
        out['revert_in_s'] = n.get('revert_in_s')
    return out


def _fresh(section, now, max_age_s):
    rx = (section or {}).get('_rx_monotonic')
    return section if rx is not None and 0 <= now - rx <= max_age_s else None


def rtk_telemetry(gnss, now):
    """/gnss/status -> app 的 rtk 段；RTK 节点 2 s 没更新就只报 stale，不给旧的定位等级。"""
    g = _fresh(gnss, now, RTK_STALE_S)
    if g is None:
        return {'stale': True}
    n = g.get('ntrip') or {}
    return {'stale': False, 'fix': g.get('rtk', 'NONE'), 'sats': g.get('sats'),
            'diff_age': _num(g.get('diff_age'), 1), 'sigma_h': _num(g.get('sigma_h'), 3),
            'heading_ok': bool(g.get('heading_ok')), 'baseline_m': _num(g.get('baseline_m'), 3),
            'receiver_ok': bool(g.get('receiver_ok')),
            # single：这一路是单天线流动站（定位取它 5 Hz 的 $INS.NAVI，没有测向）；UM982 缺副天线日志时仍是 dual
            'antenna_mode': 'single' if g.get('antenna_mode') == 'single' else 'dual',
            # 接收机 GSA 报的 PDOP（2 s 内收到的，没有为 null）；单天线 PDOP 小于 3 才可信
            'pdop': _num(g.get('pdop'), 2),
            # 接收机数据从哪来：'usb'（车上串口）/ 'tablet'（平板 WiFi 转发）/ 'bluetooth'（平板蓝牙转发）/
            # 'can'（平板 CAN 转发）/ 'tablet_usb'（平板 USB 线转发，见 gnss_bridge）；旧 RTK 节点没有
            'source': g.get('source') if g.get('source') in ('usb', 'tablet', 'bluetooth', 'can', 'tablet_usb') else None,
            # 平板转发（WiFi、蓝牙、CAN 或 USB 线）连着车
            'tablet_connected': any((g.get(k) or {}).get('connected')
                                    for k in ('tablet', 'bluetooth', 'can', 'tablet_usb')),
            'antennas': {name: {
                'available': bool(a.get('available')), 'source': a.get('source'),
                'sol': a.get('sol'), 'fix': a.get('fix', 'NONE'),
                'sats_used': a.get('sats_used') if a.get('available') else None,
                'sats_tracked': a.get('sats_tracked') if a.get('available') else None,
                'age_s': _num(a.get('age_s'), 1),
                # 仅副天线：与主天线同一时刻的距离、是否与安装基线相符（不符时界面不能显示"固定"）
                'offset_m': _num(a.get('offset_m'), 3), 'consistent': a.get('consistent')}
                for name in ('ant1', 'ant2')
                for a in [(g.get('antennas') or {}).get(name) or {}]},
            'heading': None if not g.get('heading') else dict(
                {k: g['heading'].get(k) for k in ('sol', 'fix', 'sats_used', 'sats_tracked', 'length_m', 'pitch_deg',
                                                   'sigma_deg', 'ref_m', 'valid')},
                # 双天线测出的车头方向（ENU 度，东 0 逆时针）：只在测向有效时给
                yaw_deg=_num(g['heading'].get('yaw_deg'), 2) if g['heading'].get('valid') is True else None),
            # 定位来源：'total_station' 时 App 不显示卫星数 / RTK 固定解，改显示全站仪锁定、数据频率和设站（用户 12-01）
            'position_source': g['source'] if g.get('source') in STATION_MODES else 'gnss',
            'total_station': total_station_telemetry(g.get('total_station')) if g.get('source') in STATION_MODES
            else None,
            'ntrip': {'configured': bool(n.get('configured')), 'connected': bool(n.get('connected')),
                      **({'enabled': n['enabled']} if isinstance(n.get('enabled'), bool) else {}),
                      'error': n.get('error'), 'age_s': _num(n.get('age_s'), 1),
                      'config_revision': n.get('config_revision'), 'config_error': n.get('config_error'),
                      'bytes': n.get('bytes', 0),
                      # 车端 CORS 暂停的原因：'tablet' = 数据来自平板（WiFi 或蓝牙转发），差分由平板自己连；没暂停为 None
                      'paused': n.get('paused') if n.get('paused') in ('tablet',) else None}}


def total_station_telemetry(ts):
    """/gnss/status 的 total_station 段 → App：连没连、频率、最近一点多久以前、锁定、设站、不能开始作业的原因。"""
    if not isinstance(ts, dict):
        return None
    ln = ts.get('ln160') if isinstance(ts.get('ln160'), dict) else {}
    st = ln.get('station') if isinstance(ln.get('station'), dict) else {}
    prism = ts.get('prism') or {}
    return {'input': ts.get('input'), 'connected': bool(ts.get('connected')), 'error': ts.get('error'),
            'prism': {key: _num(prism.get(key), 5) for key in ('east', 'north', 'sample_mono', 'frame')} if prism else None,
            'rate_hz': _num(ts.get('rate_hz'), 1), 'age_s': _num(ts.get('age_s'), 2),
            'instrument_hz': _num(ln.get('hz'), 1), 'quality': ln.get('quality'),
            'quality_text': ln.get('quality_text'), 'locked': ln.get('quality') in ('valid', 'averaging'),
            'station': {k: st.get(k) for k in ('mode', 'mode_text', 'valid', 'reason', 'generation', 'gap',
                                               'disconnected_s', 'hz_clockwise')} if st else None,
            'start_problem': ts.get('start_problem'), 'latency_s': _num(ts.get('latency_s'), 3)}


def line_telemetry(line, now):
    """/line/status -> app 的 line 段；走直线节点没在跑时只报 stale。"""
    ln = _fresh(line, now, LINE_STALE_S)
    if ln is None:
        return {'stale': True}
    tr = ln.get('tracker') or {}
    stats = tr.get('stats') or {}
    pose = ln.get('pose')
    estimation = _line_estimation(ln)
    return {
        'stale': False, 'phase': ln.get('phase'), 'message': ln.get('message'),
        # 融合正在按哪种天线算（single 时杠杆臂是右天线位置）；phase ORIENTING 时 orient 是定车头走了多远
        'antenna_mode': 'single' if ln.get('antenna_mode') == 'single' else 'dual',
        **({'orient': ln['orient']} if ln.get('orient') is not None else {}),
        **({'operations': ln['operations']} if ln.get('operations') is not None else {}),
        **({'imu_hold_test': ln['imu_hold_test']} if ln.get('imu_hold_test') is not None else {}),
        **({'imu_sources': ln['imu_sources']} if isinstance(ln.get('imu_sources'),dict) else {}),
        **({'estimation': estimation} if estimation is not None else {}),
        'cruise': _num(ln.get('cruise')), 'motion_mode': ln.get('motion_mode'),
        'points': {},       # 原来是 A、B 点；定点画线删了，留空对象，遥测格式不变
        'pose': None if not pose else {
            'x': _num(pose.get('x'), 3), 'y': _num(pose.get('y'), 3), 'yaw_deg': _num(pose.get('yaw_deg'), 2),
            'speed': _num(pose.get('speed')), 'quality': pose.get('quality'), 'usable': bool(pose.get('usable')),
            'sigma_xy': _num(pose.get('sigma_xy'), 4), 'sigma_yaw_deg': _num(pose.get('sigma_yaw_deg'), 3),
            'reasons': pose.get('reasons') or []},
        'track': {'state': tr.get('state'), 'reason': tr.get('reason'), 'e': _num(tr.get('e'), 4),
                  'heading_err_deg': _num(tr.get('heading_err_deg'), 2), 's': _num(tr.get('s'), 3),
                  'length': _num(tr.get('length'), 3), 'v_cmd': _num(tr.get('v_cmd')),
                  'rms': _num(stats.get('rms_m'), 4), 'max': _num(stats.get('max_m'), 4),
                  # 连线路线倒车补角：当前档位（forward/reverse）、第几段 / 共几段、是否在换向点等车停稳；
                  # 差速车换段时是否正在原地转向
                  'gear': tr.get('gear', 'forward'), 'section': tr.get('section', 1),
                  'sections': tr.get('sections', 1), 'switching': bool(tr.get('switching', False)),
                  'pivoting': bool(tr.get('pivoting', False))},
        'last_result': ln.get('last_result'),
        # 路线作业：地图原点（经纬度）、天线原始定位（融合位姿没有时也能在地图上画车的位置）、车上存的路线
        'task': ln.get('task', 'line'), 'origin': ln.get('origin'), 'antenna': ln.get('antenna'),
        'route': ln.get('route'), 'route_limits': ln.get('route_limits'),
        # 诊断页：下发 / 实际曲率、RTK 与融合推算之差（米，车体系沿车头 / 向左）、离群与重置次数
        'diag': _line_diag(ln.get('diag')),
        # 车身姿态（IMU，imu_filter_madgwick）：横滚左侧抬起为正、俯仰车头压低为正（REP-103），度；
        # yaw_deg 是 IMU 自己的偏航（没有磁力计：相对 imu 组件启动时，左转为正，会漂）；没有时为 None
        'attitude': _line_attitude(ln.get('attitude')),
        # 倾斜补偿（融合按 IMU 横滚俯仰把天线三维杠杆臂投到水平面）：天线高度 m、在不在补、没补的原因
        # （no_height / attitude_stale / too_steep / imu_mismatch）、用的横滚俯仰°、补偿量（车体系前、左，m）；旧车端没有为 None
        'tilt': _line_tilt(ln.get('tilt')),
        # 定位跳动（地图上标出来）：编号、本地坐标、经纬度、最大差值 m、向左分量、持续 s、距今 s
        'rtk_events': [{k: e.get(k) for k in ('id', 'x', 'y', 'lat', 'lon', 'd', 'left', 'dur', 'age_s')}
                       for e in (ln.get('rtk_events') or []) if isinstance(e, dict)],
        # 走向滞后（地图状态栏）：deg 此刻的模型滞后角（走向 − 车头，度，没算过为 None）、max_deg 正在用的上限、
        # saved_max_deg 存着的（和 max_deg 不同 = 作业结束后换上）、follow_m 跟上距离、min_deg / max_allowed_deg 可改范围；旧车端没有为 None
        'track_lag': _line_track_lag(ln.get('track_lag')),
        # 水泵开关时机（真实模式作业中）：lead_s 提前开、lag_s 推迟关（秒）、max_s 可设上限、step_s 步长；旧车端没有为 None
        'pump_timing': _line_pump_timing(ln.get('pump_timing')),
    }


def _line_pump_timing(t):
    if not isinstance(t, dict) or _num(t.get('lead_s')) is None or _num(t.get('lag_s')) is None:
        return None
    return {k: _num(t.get(k)) for k in ('lead_s', 'lag_s', 'max_s', 'step_s')}


def _line_track_lag(t):
    if not isinstance(t, dict) or _num(t.get('max_deg')) is None:
        return None
    return {'deg': _num(t.get('deg'), 2), 'max_deg': _num(t.get('max_deg')), 'saved_max_deg': _num(t.get('saved_max_deg')),
            'follow_m': _num(t.get('follow_m')), 'min_deg': _num(t.get('min_deg')), 'max_allowed_deg': _num(t.get('max_allowed_deg'))}


def _line_attitude(a):
    if not isinstance(a, dict):
        return None
    roll, pitch = _num(a.get('roll_deg'), 2), _num(a.get('pitch_deg'), 2)
    if roll is None or pitch is None:
        return None
    return {'roll_deg': roll, 'pitch_deg': pitch, 'yaw_deg': _num(a.get('yaw_deg'), 2), 'source': a.get('source')}


def _line_tilt(t):
    if not isinstance(t, dict) or not isinstance(t.get('active'), bool):
        return None
    reason = t.get('reason')
    return {'height_m': _num(t.get('height_m'), 3), 'active': t['active'],
            'reason': reason if isinstance(reason, str) else None,
            **{k: t[k] for k in ('enabled', 'imu_zero_supported', 'zeroed', 'zero_persistent', 'calibrating') if type(t.get(k)) is bool},
            **{k: t.get(k) for k in ('blocked', 'zero_blocked', 'zero_save_error', 'calibration_progress') if k in t and (t.get(k) is None or isinstance(t.get(k), str))},
            **{k: _num(t[k], 2) for k in ('zero_roll_deg', 'zero_pitch_deg') if k in t},
            'roll_deg': _num(t.get('roll_deg'), 2), 'pitch_deg': _num(t.get('pitch_deg'), 2),
            'forward_m': _num(t.get('forward_m'), 4), 'left_m': _num(t.get('left_m'), 4)}


def _line_diag(d):
    if not isinstance(d, dict):
        return None
    return {'kappa_cmd': _num(d.get('kappa_cmd'), 4), 'kappa_act': _num(d.get('kappa_act'), 4),
            'yaw_rate': _num(d.get('yaw_rate'), 4), 'rtk_along_m': _num(d.get('rtk_along_m'), 4),
            'rtk_left_m': _num(d.get('rtk_left_m'), 4), 'position_outliers': d.get('position_outliers'),
            'position_resets': d.get('position_resets'), 'jumps': d.get('jumps')}


def _nonneg_int(v):
    return v if type(v) is int and v >= 0 else None


def _line_estimation(ln):
    """实时推算与控制来源（只读，透传 /line/status 已有字段，供平板显示现在靠卫星还是 IMU、在靠什么维持）。"""
    pose = ln.get('pose') if isinstance(ln.get('pose'), dict) else None
    tr = ln.get('tracker') if isinstance(ln.get('tracker'), dict) else None
    out = {}
    if pose is not None:
        if type(pose.get('rtk_trusted')) is bool:
            out['rtk_trusted'] = pose['rtk_trusted']
        ant = pose.get('position_antenna')
        if ant in ('main', 'second'):
            out['position_antenna'] = ant
        corr = _num(pose.get('antenna_corrected_m'), 4)
        if corr is not None and corr >= 0:
            out['antenna_corrected_m'] = corr
        hold_age = _num(pose.get('hold_age_s'), 2)
        if hold_age is not None and hold_age >= 0:
            out['hold_age_s'] = hold_age
        hold_limit = _num(pose.get('hold_limit_s'), 1)
        if hold_limit is not None and hold_limit > 0:
            out['hold_limit_s'] = hold_limit
        if pose.get('speed_source') in ('wheel', 'gnss_doppler'):
            out['speed_source'] = pose['speed_source']
        if pose.get('yaw_source') in ('imu', 'wheel', 'wheel_course'):
            out['yaw_source'] = pose['yaw_source']

    # 只在行驶中（非切换、非原地转向）透传直线 / 圆弧控制器状态，避免暂停或换段时显示上一段的旧状态
    running = (ln.get('phase') == 'RUNNING' and tr is not None and tr.get('state') == 'RUNNING'
               and not tr.get('switching') and not tr.get('pivoting'))
    if running:
        sh = tr.get('straight_hold') if isinstance(tr.get('straight_hold'), dict) else None
        if sh and (sh.get('active') is True or sh.get('control_law') in ('imu_first', 'imu_launch')):
            law = sh.get('control_law') if sh.get('control_law') in ('imu_first', 'imu_launch') else None
            w_raw = sh.get('launch_weight') if law == 'imu_launch' else sh.get('weight')
            gate = sh.get('rtk_gate')
            valid_gates = ('ok', 'precise', 'position_untrusted', 'not_fixed', 'sats_low', 'sigma_high',
                           'pair_high', 'low_sats_pair', 'quality_settling', 'baseline_out', 'quality_gate')
            s_out = {
                'active': sh.get('active') is True,
                'law': law,
                'weight': _num(w_raw, 2),
                'mode': sh.get('first_mode') if sh.get('first_mode') in ('rtk', 'imu') else None,
                'locked': sh.get('first_locked') if type(sh.get('first_locked')) is bool else None,
                'rtk_accepted': sh.get('first_rtk_accepted') if type(sh.get('first_rtk_accepted')) is bool else None,
                'rtk_gate': gate if gate in valid_gates else None,
                'rtk_precise': sh.get('rtk_precise') is True,
                'poor_sky': sh.get('first_poor_sky') is True,
                'poor_sky_exit': sh.get('first_poor_sky_exit') if sh.get('first_poor_sky_exit') in ('angle', 'offset', 'grass') else None,
                'grass': sh.get('grass') is True,
                'ground_a': _num(sh.get('ground_a'), 1),
                'position_follow': sh.get('first_position_follow') is True,
                'pull_boost': sh.get('pull_boost') is True,
                'antenna': sh.get('rtk_antenna') if sh.get('rtk_antenna') in ('main', 'second') else None,
                'source': sh.get('first_source') if sh.get('first_source') in ('learned', 'partial') else None,
                'baseline_ok': sh.get('baseline_ok') if type(sh.get('baseline_ok')) is bool else None,
                'fast': sh.get('first_fast') is True,
                'e_imu_m': _num(sh.get('first_e'), 4),
                'e_rtk_m': _num(sh.get('outer_e_rtk'), 4),
                'diff_m': _num(sh.get('first_innovation'), 4),
                'beta_deg': _num(sh.get('first_beta_deg'), 2),
                'crab_deg': _num(sh.get('first_crab_deg'), 2),
                'err_deg': _num(sh.get('error_deg'), 2),
                'bias_deg': _num(sh.get('bias_deg'), 2),
                'fit_points': _nonneg_int(sh.get('first_fit_points')),
                'fit_sigma_deg': _num(sh.get('first_fit_sigma_deg'), 2),
                'imu_only_s': _num(sh.get('first_imu_only_s'), 1),
                'jumps': _nonneg_int(sh.get('first_jumps')),
                'sigma_lp_cm': _num(sh.get('sigma_lp_cm'), 2),
            }
            out['straight'] = s_out
        ah = tr.get('arc_hold') if isinstance(tr.get('arc_hold'), dict) else None
        if ah and ah.get('active') is True:
            a_out = {
                'active': True,
                'weight': _num(ah.get('weight'), 2),
                'partial': ah.get('partial_arc') is True,
                'radial_source': ah.get('radial_source') if ah.get('radial_source') in ('rtk_paired', 'rtk_slow', 'imu_hold') else None,
                'radial_rtk_weight': _num(ah.get('radial_rtk_weight'), 2),
                'good_sky': ah.get('good_sky') is True,
                'holding': ah.get('holding') is True,
                'rtk_ok': ah.get('rtk_ok') if type(ah.get('rtk_ok')) is bool else None,
                'e_imu_m': _num(ah.get('e_est'), 4),
                'e_rtk_m': _num(ah.get('e_rtk'), 4),
                'jumps': _nonneg_int(ah.get('jumps')),
            }
            out['arc'] = a_out
    return out or None


STRAIGHT_KEYS = ('run', 'state', 'reason', 'target_deg', 'yaw_deg', 'error_deg', 'max_error_deg',
                 'within_pct', 'elapsed_s', 'speed', 'wz')


def straight_telemetry(st):
    """heading_hold.HeadingHold.status() → 遥测 straight；没有时 None（不带这一项）。数字只收有限值。
    车端的作业键是 (连接会话, app 的作业编号)：拆成 session 和 run，app 用 hello 里的 session 认自己的那次。"""
    if not isinstance(st, dict):
        return None
    out = {'imu_ok': bool(st.get('imu_ok')), 'state': st.get('state', 'idle')}
    for key in STRAIGHT_KEYS[2:]:
        if key in st:
            v = st[key]
            out[key] = v if isinstance(v, str) or v is None else _num(v, 3)
    run = st.get('run')
    if isinstance(run, tuple) and len(run) == 2:
        out['session'], run = run
    if isinstance(run, int) and not isinstance(run, bool):
        out['run'] = run
    return out


def drivers_telemetry(tuning, now):
    """驱动节点 /oid/status 的 tuning → App「驱动器参数」；旧车端、驱动节点没在跑或 3 s 没更新时为 None。"""
    t = _fresh(tuning, now, 3.0)
    if t is None:
        return None
    values = t.get('values') if isinstance(t.get('values'), dict) else {}
    defaults = t.get('defaults') if isinstance(t.get('defaults'), dict) else {}
    result = t.get('result') if isinstance(t.get('result'), dict) else None
    return {'supported': t.get('supported') is True, 'limit_a': _num(t.get('limit_a')),
            'values': {name: (values.get(name) if name == 'config_table' and type(values.get(name)) is int
                              else _num(values.get(name))) for name in DRIVER_TUNE_FIELDS},
            'defaults': {k: _num(defaults.get(k)) for k in ('accel_mps2', 'decel_mps2')},
            'sent': t.get('sent') is True, 'reapplied': t.get('reapplied') if type(t.get('reapplied')) is int else 0,
            'error': t.get('error') if isinstance(t.get('error'), str) else None,
            'result': ({'id': str(result.get('id')), 'ok': result.get('ok') if type(result.get('ok')) is bool else None,
                        'message': str(result.get('message') or '')} if result else None)}


def load_telemetry(load, now):
    """驱动节点 /oid/trace 的左右轮实时电流 → App 遥测 drive.motor_a / bus_a；超过 1 s 没更新为 None。"""
    d = _fresh(load, now, 1.0)
    if d is None:
        return None
    out = {}
    for key in ('motor_a', 'bus_a'):
        raw = d.get(key)
        if isinstance(raw, (list, tuple)) and len(raw) >= 2:
            pair = [_num(raw[0], 2), _num(raw[1], 2)]
            if pair[0] is not None or pair[1] is not None:
                out[key] = pair
    return out or None


def build_telemetry(snap, *, now, seq):
    """radar_web_server 的 state 快照 -> 紧凑遥测。"""
    wt = snap.get('wheeltec') or {}
    vel = (wt.get('telemetry') or {}).get('velocity') or [None, None, None]
    motion = snap.get('motion') or {}
    manual = snap.get('manual_override') or {}

    out = {
        'type': 'tel', 'seq': seq, 't': round(now, 3),
        'link': {'chassis_age_s': _num(snap.get('wheeltec_status_age_s')),
                 'chassis_ok': bool(wt.get('connected')) and not wt.get('holding', False)},
        'battery': {'v': _num(snap.get('voltage')), 'pct': snap.get('battery_pct')},
        'motion': {'mode': motion.get('mode', 'UNKNOWN'), 'healthy': bool(motion.get('healthy')),
                   'fresh': bool(snap.get('motion_fresh')),
                   'reason': motion.get('reason'),
                   'faults': motion.get('health_faults') or [],
                   'waiting_stationary': bool(motion.get('waiting_stationary')),
                   # RTK 路线（NAVIGATION）是否经过雷达防撞（协议保留；Gen5 驱动没有防撞层，为 None）
                   'nav_lidar': (wt.get('guard') or {}).get('navigation_uses_lidar')},
        'drive': {'speed': _num(vel[0]), 'yaw_rate': _num(vel[2]),
                  'manual': bool(manual.get('active')),
                  'steer_deg': _num(manual.get('steer_deg'), 1)},
        'rtk': rtk_telemetry(snap.get('gnss'), now),
        'line': line_telemetry(snap.get('line'), now),
    }
    line = _fresh(snap.get('line'), now, LINE_STALE_S) or {}
    selected = line.get('position_mode')
    if selected in POSITION_MODES:
        receiver = out['rtk']
        active = selected if not receiver['stale'] and receiver['position_source'] == selected else None
        out['position_mode'] = {'selected': selected, 'active': active, 'supported': POSITION_MODES}
        if active is None:
            out['rtk'] = {'stale': True}
    load = load_telemetry(snap.get('oid_load'), now)
    if load is not None:
        out['drive'].update(load)
    if type(motion.get('push_mode')) is bool:
        out['motion'].update(push_mode=motion['push_mode'], push_released=bool(motion.get('push_released')))
    if type(motion.get('auto_release')) is bool:
        out['motion']['auto_release'] = motion['auto_release']
        if type(motion.get('wheels_released')) is bool:
            out['motion']['wheels_released'] = motion['wheels_released']
    straight = straight_telemetry(snap.get('straight'))
    if straight is not None:
        out['straight'] = straight
    network = network_telemetry(snap.get('network'))
    if network is not None:
        out['network'] = network
    if isinstance(snap.get('pump'), dict):
        out['pump'] = snap['pump']
    drivers = drivers_telemetry(snap.get('oid_tuning'), now)
    if drivers is not None:
        out['drivers'] = drivers
    ln = ln160_telemetry(snap.get('ln160'), now)
    if ln is not None:
        out['ln160'] = ln
    return out


# =============================================================================
# 发现:路由器 WiFi 与车载热点都要能找到车
# =============================================================================

def broadcast_addresses(ip_output):
    """解析 `ip -o -4 addr show` 输出里各网卡的广播地址(不含回环)。

    >>> broadcast_addresses('2: wlan0    inet 192.168.2.40/24 brd 192.168.2.255 scope global wlan0\\n'
    ...                     '1: lo    inet 127.0.0.1/8 scope host lo\\n'
    ...                     '5: wlan1    inet 10.42.0.1/24 brd 10.42.0.255 scope global wlan1')
    ['192.168.2.255', '10.42.0.255']
    """
    out = []
    for line in ip_output.splitlines():
        parts = line.split()
        if 'brd' in parts:
            addr = parts[parts.index('brd') + 1]
            if not addr.startswith('127.') and addr not in out:
                out.append(addr)
    return out


def beacon(name, port, profile_hash_value):
    """UDP 发现广播内容。"""
    return json.dumps({'magic': DISCOVERY_MAGIC, 'v': PROTOCOL_VERSION, 'name': name,
                       'port': port, 'profile': profile_hash_value},
                      separators=(',', ':')).encode('utf-8')
