"""Topcon LN-160（LN-100 系列）全站仪：协议组帧/拆帧/解析、App 指令校验、一条 SPP 连接上的收发会话。

纯 Python，不依赖 ROS、不碰蓝牙：蓝牙连接在 ln160_link.py，ROS 节点在 ln160_node.py。
协议依据《Interface Manual – LN-100 Edition》（LN-160 同一套指令）：
  帧    @ID[,P1,P2...],CS<cr>，CS = 从 @ 到最后一个逗号逐字节相加取低 8 位，两位大写十六进制
  应答  @ID,<06>,CS（ACK）/ @ID,<15>,E***,CS（NAK），2 s 内回；部分指令之后再报 @ID,OK 或 @ID,E***
  单位  角度用「圈」（360° = 1.0），距离米；竖直角 0 = 天顶
仪器同一时间只认一条指令（忙时回 E297），所以这里一问一答排队：等到 ACK/NAK 或 2 s 超时再发下一条。

App 上的基本操作照搬 LaserLevelControl（斑图智控 3D 施工 App，com.xiba.laserlevel）全站仪控制弹窗：
  刷新        ONUMB → MBATT → OSTNG（→ MFILD，没开流时）
  开始跟踪    SFILD → SMOTR → RTRCK,0 → MFILD（重开显示用数据流）
  停止跟踪    SMOTR
  倾斜校正    LSLON / LSLOF；指示灯 LGLON,0,2 / LGLOF
  按住旋转    RSSPD,0,±10，松手 SMOTR；按住超过 10 s 自动停，松手后才能再转
  保存参数    ISTNG → ITRGT → IATMS → OSTNG 回读（蜂鸣器、自动关机对得上才算保存成功）
读数质量判定顺序也同那边（LnStationProtocol.measurement）。
"""
from collections import deque
import math
import re
import time

ACK, NAK = '\x06', '\x15'
CR = b'\r'
ID_RE = re.compile(r'[A-Z]{5}')
# 参数只能是 20H–7EH 的可见字符，逗号是分隔符不能出现在参数里
PARAM_RE = re.compile(r'[\x20-\x2b\x2d-\x7e]*')
ACK_TIMEOUT_S = 2.5          # 手册：ACK/NAK 2 s
DATA_TIMEOUT_S = 3.0         # 查询类 ACK 之后等数据 / LGLON 等 OK（同 LaserLevelControl）
# 这些指令 ACK 之后仪器还要回一帧数据（或操作结果）；收到之前不发下一条
WAIT_DATA = ('ONUMB', 'MBATT', 'OSTNG', 'OCOND', 'LGLON')
MFILD_RESTART_S = 2.0        # 开着流却 2 s 没有 MFILD：同一连接里重发 MFILD
SILENT_RECONNECT_S = 10.0    # 开着流却 10 s 一个字节都没收到：断开重连（手册 MFILD 数据超时 10 s）
JOG_HOLD_S = 1.0             # App 点动每 0.3 s 续一次，1 s 没续车端自己发 SMOTR（防 App 断线后一直转）
JOG_MAX_S = 10.0             # 按住转动最长 10 s 自动停（同 LaserLevelControl），要再转先松手
HOLD_VALID_S = 5.0           # 斜距暂时 E297（还没刷新）时，最多沿用 5 s 内的上一个有效读数
DISTANCE_RANGE_M = (0.9, 130.0)   # LN-160 + 360° 棱镜测距范围（官方资料；同 LaserLevelControl）
MAX_FRAME_BYTES = 512

# 仪器参数（ISTNG / ITRGT / IATMS）。蜂鸣器和自动关机能用 OSTNG 读回来；棱镜和气象读不回来，
# 存的是上次保存成功的值（默认值同 LaserLevelControl）。
SETTINGS_DEFAULT = {'buzzer': 1, 'power_off': 4, 'prism_type': 1, 'diameter': 34, 'constant': -7.0,
                    'temperature': 15, 'pressure': 1013}
POWER_OFF_MINUTES = (0, 5, 10, 20, 30, 60)      # ISTNG 第 2 个参数 0–5 对应的分钟（0 = 不自动关机）

# 一帧 MFILD 读数的质量
QUALITY_TEXT = {
    'valid': '有效', 'averaging': '平均中', 'no_distance': '没有斜距', 'waiting_distance': '等待距离刷新',
    'out_of_range': '超出测距范围 0.9–130 m', 'tracking_lost': '棱镜失锁', 'not_tracking': '未跟踪',
    'rotating': '转动中', 'tilt': '倾斜超出补偿', 'leveling': '整平中', 'angle_range': '竖直角超限',
    'error': '仪器报错',
}
GOOD_QUALITY = ('valid', 'averaging')

# 手册第 10 章错误码 → App 上显示的话
ERRORS = {
    'E114': '仪器倾斜超出补偿范围', 'E115': '倾斜异常，请停止转动后重新自动调平',
    'E180': '测角光强调整超时，请重测', 'E181': '测角光强调整超时，请重测',
    'E200': '测距错误，请重测', 'E210': '超出测距范围', 'E251': '自检错误，请重启仪器',
    'E297': '仪器忙，稍后再发', 'E369': '自动调平失败，请检查架设后重新调平',
    'E540': '电机驱动故障', 'E572': '转动定位超时', 'E575': '目标丢失', 'E577': '竖直角超出限位',
    'E579': '找不到目标', 'E840': '仪器正被别的控制器控制', 'E897': '演示模式（未激活）',
    'E899': '仪器被用户锁定',
}
LAYOUT_TEXT = {0: '待机', 1: '转动中', 2: '锁定', 3: '丢失（搜索中）'}
TRACK_TEXT = {0: '待机', 2: '锁定', 3: '丢失（搜索中）'}
BATTERY_TEXT = {5: '≥90%', 4: '≥50%', 3: '≥10%', 2: '>0%', 1: '电量低', 0: '关机电量'}


def error_text(code):
    return ERRORS.get(code, '错误 ' + code) if code else ''


def checksum(body):
    return '%02X' % (sum(body) & 0xFF)


def build(cmd, *params):
    """组一条指令帧（bytes）。参数原样转成字符串，不合规抛 ValueError。"""
    if not isinstance(cmd, str) or not ID_RE.fullmatch(cmd):
        raise ValueError('指令 ID 必须是 5 个大写字母')
    text = []
    for p in params:
        s = str(p)
        if not PARAM_RE.fullmatch(s):
            raise ValueError('参数只能是可见 ASCII 字符且不能含逗号')
        text.append(s)
    body = ('@' + cmd + ''.join(',' + s for s in text) + ',').encode('ascii')
    return body + checksum(body).encode('ascii') + CR


class Frame:
    __slots__ = ('cmd', 'fields', 'ack', 'text')

    def __init__(self, cmd, fields, ack, text):
        self.cmd, self.fields, self.ack, self.text = cmd, fields, ack, text

    @property
    def error(self):
        """NAK 或操作结果里带的 E*** 错误码（没有为 None）。"""
        for f in self.fields:
            if re.fullmatch(r'E\d{3}', f.strip()):
                return f.strip()
        return None

    def __repr__(self):
        return 'Frame(%r)' % self.text


def printable(raw):
    """日志里显示用：ACK/NAK 换成 <ACK>/<NAK>，去掉回车。"""
    s = raw.decode('ascii', 'replace') if isinstance(raw, (bytes, bytearray)) else str(raw)
    return s.replace(ACK, '<ACK>').replace(NAK, '<NAK>').strip('\r\n')


def parse_frame(raw):
    """一行（不含 <cr>）→ Frame；校验和不对或格式不对返回 None。"""
    raw = bytes(raw).strip(b'\r\n')
    at = raw.find(b'@')
    if at < 0:
        return None
    raw = raw[at:]
    comma = raw.rfind(b',')
    if comma < 0 or len(raw) - comma - 1 != 2:
        return None
    if checksum(raw[:comma + 1]) != raw[comma + 1:].decode('ascii', 'replace').upper():
        return None
    parts = raw[:comma].decode('ascii', 'replace').split(',')
    cmd = parts[0][1:].strip()       # 手册示例里有「@ LGLOF」这种多一个空格的
    if not ID_RE.fullmatch(cmd):
        return None
    fields = parts[1:]
    ack = True if fields[:1] == [ACK] else False if fields[:1] == [NAK] else None
    return Frame(cmd, fields, ack, printable(raw))


class Splitter:
    """把蓝牙收到的字节流按 <cr> 切成行；LF 丢掉；一行超长（不是 LN 协议）整段扔掉。"""
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        lines = []
        while True:
            i = self.buf.find(CR)
            if i < 0:
                break
            line = bytes(self.buf[:i]).replace(b'\n', b'')
            del self.buf[:i + 1]
            if line:
                lines.append(line)
        if len(self.buf) > MAX_FRAME_BYTES:
            self.buf.clear()
        return lines


def _num(s):
    s = s.strip()
    if not s or s.startswith('E'):
        return None
    try:
        v = float(s)
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def _int(s):
    try:
        return int(s.strip())
    except ValueError:
        return None


def parse_mfild(fields):
    """MFILD 数据帧的 10 个字段 → dict；斜距没有时（没在追踪/放样）为 None。字段里的 E*** 收进 errors。"""
    if len(fields) < 10 or fields[0] in (ACK, NAK):
        return None
    errors = [f.strip() for f in fields[:10] if re.fullmatch(r'E\d{3}', f.strip())]
    d = {
        'distance_m': _num(fields[0]), 'v_turns': _num(fields[1]), 'h_turns': _num(fields[2]),
        'layout': _int(fields[3]), 'tracking': _int(fields[4]), 'rotation': _int(fields[5]),
        'tilt': _int(fields[6]), 'leveling': _int(fields[7]), 'average': _int(fields[8]),
        'v_status': _int(fields[9]), 'errors': errors,
        'distance_error': fields[0].strip() if fields[0].strip().startswith('E') else None,
    }
    d['quality'] = mfild_quality(fields, d)
    return d


def mfild_quality(fields, d):
    """这一帧能不能当有效读数。判定顺序同 LaserLevelControl LnStationProtocol.measurement：
    仪器报错 → 没斜距 → 角度 → 失锁 / 转动 / 未跟踪 → 倾斜（1 = 补偿范围内）→ 整平 → 竖直角 → 平均中 → 有效。"""
    status = [d[k] for k in ('layout', 'tracking', 'rotation', 'tilt', 'leveling', 'average', 'v_status')]
    if any(x is None for x in status):
        return 'error'
    _, tracking, rotation, tilt, leveling, average, v_status = status
    if d['distance_error'] == 'E297' and not any(f.strip().startswith('E') for f in fields[1:3]):
        return 'waiting_distance'
    if any(f.strip().startswith('E') for f in fields[:3]):
        return 'error'
    dist = d['distance_m']
    if dist is None:
        return 'no_distance' if not fields[0].strip() else 'error'
    if not DISTANCE_RANGE_M[0] <= dist <= DISTANCE_RANGE_M[1]:
        return 'out_of_range'
    v, h = d['v_turns'], d['h_turns']
    if v is None or h is None or not (0.0 <= v < 1.0 and 0.0 <= h < 1.0):
        return 'error'
    if tracking == 3:
        return 'tracking_lost'
    if tracking != 2:
        return 'rotating' if rotation != 0 else 'not_tracking'
    if tilt != 1:
        return 'tilt'
    if leveling != 0:
        return 'leveling'
    if v_status != 0:
        return 'angle_range'
    if average != 0:
        return 'averaging'
    return 'valid'


def hold_last_valid(d):
    """斜距暂时 E297 但别的都正常（锁定、倾斜补偿内、没整平、竖直角正常）时，上一有效读数可以先留着。"""
    return (d['distance_error'] == 'E297' and d['v_turns'] is not None and d['h_turns'] is not None
            and d['tracking'] == 2 and d['tilt'] == 1 and d['v_status'] == 0 and d['leveling'] == 0)


def validate_settings(values):
    """App 的「保存参数」→ 规范化后的 dict；不合规抛 ValueError（中文原因）。范围同手册 / LaserLevelControl。"""
    if not isinstance(values, dict):
        raise ValueError('参数必须是对象')
    limits = {'buzzer': (0, 1), 'power_off': (0, 5), 'prism_type': (0, 1), 'diameter': (1, 300),
              'temperature': (-30, 60), 'pressure': (500, 1400)}
    names = {'buzzer': '蜂鸣器', 'power_off': '自动关机', 'prism_type': '棱镜类型', 'diameter': '棱镜直径',
             'temperature': '温度', 'pressure': '气压'}
    out = {}
    for key, (lo, hi) in limits.items():
        v = values.get(key, SETTINGS_DEFAULT[key] if key == 'buzzer' else None)
        if type(v) is not int or not lo <= v <= hi:
            raise ValueError('%s 必须是 %d–%d 的整数' % (names[key], lo, hi))
        out[key] = v
    c = values.get('constant')
    if isinstance(c, bool) or not isinstance(c, (int, float)) or not math.isfinite(c) or not -99.9 <= c <= 99.9:
        raise ValueError('棱镜常数必须是 -99.9–99.9 的数')
    out['constant'] = round(float(c), 1)        # ITRGT 只有一位小数，存的就是发出去的值
    return out


def _height(d):
    """斜距 × cos(天顶距)：棱镜比仪器中心高多少（米）；没斜距为 None。"""
    if d.get('distance_m') is None or d.get('v_turns') is None:
        return None
    return round(d['distance_m'] * math.cos(d['v_turns'] * 2.0 * math.pi), 4)


def polar_to_local(distance_m, v_turns, h_turns, clockwise=None):
    """斜距 + 天顶距 + 水平角（圈）→ 以仪器中心为原点的右手系 (x, y, z)，米。

    x 指向水平角 0 方向，y 在其左侧（逆时针 90°），z 向上（REP-103）。仪器还没设站定向，这只是仪器自己的坐标。
    clockwise：水平角是否顺时针增大；None 按 user_rules.TS_HA_CLOCKWISE（默认顺时针，真机还没核对，
    反了只改那一项，/ln160/point、App 上的仪器坐标、定位换算一起跟着变）。
    """
    if clockwise is None:
        import user_rules
        clockwise = user_rules.TS_HA_CLOCKWISE
    v = v_turns * 2.0 * math.pi
    h = h_turns * 2.0 * math.pi
    hd = distance_m * math.sin(v)
    y = hd * math.sin(h)
    return hd * math.cos(h), (-y if clockwise else y), distance_m * math.cos(v)


# ---------------------------------------------------------------------------
# App 能发的指令：ID → (最少参数个数, [(类型, 下限, 上限), ...])。类型 i 整数 / f 小数（max 开区间用 hi_open）。
# 不在表里的 ID 只查格式（App「自定义指令」用）。
# ---------------------------------------------------------------------------
SPEC = {
    'MFILD': (0, [('i', 0, 2), ('i', 0, 4)]),      # 输出频率 0=20Hz/1=10Hz/2=5Hz，平均次数 0/1/2/3/4
    'SFILD': (0, []),
    'MTILT': (0, [('i', 0, 2)]), 'STILT': (0, []),
    'MBATT': (0, []), 'SBATT': (0, []),
    'ONUMB': (0, []), 'OCOND': (0, []), 'OSTNG': (0, []),
    'ISTNG': (2, [('i', 0, 1), ('i', 0, 5)]),      # 蜂鸣器，自动关机 0/5/10/20/30/60 分
    'IHANG': (1, [('f', 0.0, 0.99999999)]),        # 置水平角（圈）
    'ITRGT': (3, [('i', 0, 1), ('i', 1, 300), ('f', -99.9, 99.9)]),  # 棱镜类型、直径 mm、常数 mm
    'IATMS': (2, [('i', -30, 60), ('i', 500, 1400)]),  # 温度 °C、气压 hPa
    'ITLCR': (1, [('i', 0, 1)]),                   # 倾斜补偿
    'LPWOF': (0, []),                              # 关机
    'LSLON': (0, []), 'LSLOF': (0, []),            # 自动调平开始/停止
    'LGLON': (0, [('i', 0, 1), ('i', 0, 2)]), 'LGLOF': (0, []),   # 导向灯
    'LLPON': (0, [('i', 0, 1), ('i', 0, 1)]), 'LLPOF': (0, []),   # 激光指示
    'RSPOS': (5, [('i', 0, 1), ('i', 0, 1), ('f', -0.5, 0.99999999), ('i', 0, 1), ('f', -0.5, 0.99999999)]),
    'RSSPD': (2, [('i', -12, 12), ('i', -12, 12)]),  # 竖直、水平转速档 ±1..±12（1/32–64 °/s）
    'RTRCK': (1, [('i', 0, 1)]),                   # 自动追踪：0 全局搜索 / 1 竖直搜索
    'RLAYO': (2, [('f', 0.0, 0.99999999), ('f', 0.0, 1000.0)]),   # 放样：水平角、计划距离
    'SMOTR': (0, []),                              # 停止转动（追踪、放样、转动都停）
}
STOP_COMMANDS = ('SMOTR', 'SFILD', 'LSLOF', 'LGLOF', 'LLPOF')


def validate_send(cmd, params):
    """App 发来的一条指令 → (ID, 规范化后的参数列表)；不合规抛 ValueError（中文原因）。"""
    if not isinstance(cmd, str) or not ID_RE.fullmatch(cmd.strip().upper()):
        raise ValueError('指令 ID 必须是 5 个字母')
    cmd = cmd.strip().upper()
    if params is None:
        params = []
    if not isinstance(params, list) or len(params) > 12:
        raise ValueError('参数必须是列表（最多 12 个）')
    out = []
    for p in params:
        if isinstance(p, bool) or not isinstance(p, (str, int, float)):
            raise ValueError('参数只能是数字或字符串')
        if isinstance(p, float) and not math.isfinite(p):
            raise ValueError('参数必须是有限数值')
        s = p if isinstance(p, str) else ('%.8f' % p).rstrip('0').rstrip('.') if isinstance(p, float) else str(p)
        s = s.strip()
        if not PARAM_RE.fullmatch(s) or len(s) > 64:
            raise ValueError('参数只能是可见 ASCII 字符、不能含逗号')
        out.append(s)
    spec = SPEC.get(cmd)
    if spec is None:
        return cmd, out
    need, kinds = spec
    if not need <= len(out) <= len(kinds):
        raise ValueError('%s 需要 %d–%d 个参数' % (cmd, need, len(kinds)) if need != len(kinds)
                         else '%s 需要 %d 个参数' % (cmd, need))
    for i, s in enumerate(out):
        kind, lo, hi = kinds[i]
        try:
            v = int(s) if kind == 'i' else float(s)
        except ValueError:
            raise ValueError('%s 第 %d 个参数必须是%s' % (cmd, i + 1, '整数' if kind == 'i' else '数字')) from None
        if not (lo <= v <= hi) or (kind == 'f' and not math.isfinite(v)):
            raise ValueError('%s 第 %d 个参数超出范围 %g–%g' % (cmd, i + 1, lo, hi))
    return cmd, out


class Session:
    """一条已连上的 SPP 链路上的收发。外面给 write(bytes)，收到的字节喂 feed()，定时调 tick()。

    - start()：查型号序列号、开电量上报（之后仪器每 30 s 自己报）、读设置、开 MFILD 数据流；
    - send()：App 的指令排队，一问一答；停止类指令插队；
    - track() / refresh() / save_settings()：照 LaserLevelControl 的指令顺序排一串；
    - jog()：App 按住转动按钮时续发，松开、1 s 没续或按住超过 10 s 都发 SMOTR 停；
    - tick() 返回 'reconnect' 时外面断开重连（开着流却 10 s 没收到任何字节）。
    """

    def __init__(self, write, clock=time.monotonic, wall=time.time, rate=0, average=0, log_size=40,
                 settings=None, on_settings=None):
        self.write_raw, self.clock, self.wall = write, clock, wall
        self.rate, self.average = rate, average
        self.splitter = Splitter()
        self.queue = deque()
        self.pending = None          # (cmd, frame, 发出/ACK 时刻, origin, req_id, 'ack' 等应答 / 'data' 等数据)
        self.log = deque(maxlen=log_size)
        self.results = deque(maxlen=8)
        self.stream_wanted = False
        self.mfild = None
        self.mfild_at = None
        self.mfild_times = deque()
        self.last_rx_at = None
        self.stream_started_at = None
        self.restart_at = 0.0
        self.restarts = 0
        self.bad_frames = 0
        self.rx_bytes = self.tx_bytes = 0
        self.model = self.serial = None
        self.firmware = []
        self.battery = None
        self.battery_at = None
        self.saved = dict(SETTINGS_DEFAULT, **(settings or {}))   # 上次保存成功的参数（棱镜、气象读不回来）
        self.on_settings = on_settings                            # 保存成功时回调（车端记到状态文件）
        self.ostng = None             # 这次连接 OSTNG 读到的 {'buzzer','power_off'}
        self.saving = None            # 正在保存的参数
        self.settings_save = None     # {'state': saving/ok/failed, 'message', 'id'}
        self.condition = None
        self.valid = None             # 最近一帧有效读数（MFILD dict）及时刻
        self.valid_at = None
        self.requeried = False
        self.info_missed = False      # 连上时 ONUMB 没拿到（忙 / 超时）
        self.jog_hv = (0, 0)
        self.jog_until = None
        self.jog_started = None
        self.jog_blocked = False      # 按住超过 10 s 被自动停：App 松手（发 0,0）之前不再转
        self.lights = {'guide': None, 'laser': None}

    # ---- 发送 -------------------------------------------------------------
    def _log(self, direction, text, note=None):
        entry = {'t': round(self.wall(), 3), 'dir': direction, 'text': text[:120]}
        if note:
            entry['note'] = note
        self.log.append(entry)

    def _result(self, cmd, ok, message, origin, req_id=None):
        if cmd == 'ONUMB' and not ok:
            self.info_missed = True
        r = {'t': round(self.wall(), 3), 'cmd': cmd, 'ok': ok, 'message': message, 'origin': origin}
        if req_id:
            r['id'] = req_id
        self.results.append(r)

    def send(self, cmd, params=(), origin='app', req_id=None, front=None):
        """排队一条指令（已校验）。停止类默认插到队首。"""
        frame = build(cmd, *params)
        item = (cmd, frame, origin, req_id)
        if front is None:
            front = cmd in STOP_COMMANDS or (cmd == 'RSSPD' and tuple(params) == ('0', '0'))
        if cmd in ('RSSPD', 'SMOTR'):
            # 还没发出去的点动只留最新一条；停转时排着的点动全扔掉（不然停完又转起来）
            self.queue = deque(q for q in self.queue if q[0] != 'RSSPD')
        if front:
            self.queue.appendleft(item)
        else:
            self.queue.append(item)
        if cmd == 'MFILD':
            self.stream_wanted = True
            self.stream_started_at = self.clock()
        elif cmd == 'SFILD':
            self.stream_wanted = False
        self._pump()

    def _pump(self):
        if self.pending is not None or not self.queue:
            return
        cmd, frame, origin, req_id = self.queue.popleft()
        self.write_raw(frame)
        self.tx_bytes += len(frame)
        self.pending = (cmd, frame, self.clock(), origin, req_id, 'ack')
        if not (origin == 'auto' and cmd == 'MFILD' and self.restarts):
            self._log('tx', printable(frame), None if origin == 'app' else origin)

    def _stream_params(self):
        return (str(self.rate), str(self.average))

    def start(self):
        self.send('ONUMB', origin='auto')
        self.send('MBATT', origin='auto')
        self.send('OSTNG', origin='auto')
        self.send('MFILD', self._stream_params(), origin='auto')

    def refresh(self, req_id=None):
        """刷新：型号序列号固件、电量、设置；没开流时顺便开流。结果按 req_id 记在 OSTNG 那条上。"""
        self.send('ONUMB', origin='refresh')
        self.send('MBATT', origin='refresh')
        self.send('OSTNG', origin='app', req_id=req_id)
        if not self.stream_wanted:
            self.send('MFILD', self._stream_params(), origin='auto')

    def track(self, req_id=None):
        """开始跟踪：SFILD → SMOTR → RTRCK,0（全局搜索）→ 重开数据流。结果按 req_id 记在 RTRCK 那条上。"""
        self.send('SFILD', origin='track', front=False)
        self.send('SMOTR', origin='track', front=False)
        self.send('RTRCK', ('0',), origin='app', req_id=req_id, front=False)
        self.send('MFILD', self._stream_params(), origin='auto', front=False)

    def save_settings(self, values, req_id=None):
        """保存参数（values 已经过 validate_settings）：ISTNG → ITRGT → IATMS → OSTNG 回读。"""
        self.saving = dict(values)
        self.settings_save = {'state': 'saving', 'message': '正在写入仪器参数…', 'id': req_id}
        self.send('ISTNG', (str(values['buzzer']), str(values['power_off'])), origin='settings')
        self.send('ITRGT', (str(values['prism_type']), str(values['diameter']), '%.1f' % values['constant']),
                  origin='settings')
        self.send('IATMS', (str(values['temperature']), str(values['pressure'])), origin='settings')
        self.send('OSTNG', origin='settings')

    def _settings_done(self, ok, message):
        save = self.settings_save or {}
        self.settings_save = {'state': 'ok' if ok else 'failed', 'message': message, 'id': save.get('id')}
        self._result('SAVE', ok, message, 'app', save.get('id'))
        if ok:
            self.saved = dict(self.saving)
            if self.on_settings is not None:
                self.on_settings(dict(self.saved))
        else:
            # 后面还没发的参数指令不发了
            self.queue = deque(q for q in self.queue if q[2] != 'settings')
        self.saving = None

    def jog(self, h, v):
        """App 按住转动：h/v 是 RSSPD 档位（-12..12）。和上次一样只续时间，不重复发；松手（0,0）发 SMOTR。"""
        now = self.clock()
        if (h, v) == (0, 0):
            self.jog_until = None
            self.jog_blocked = False
            if self.jog_hv != (0, 0):
                self.jog_hv = (0, 0)
                self.send('SMOTR', origin='jog')
            return
        if self.jog_blocked:
            return
        self.jog_until = now + JOG_HOLD_S
        if (h, v) != self.jog_hv:
            if self.jog_hv == (0, 0):
                self.jog_started = now
            self.jog_hv = (h, v)
            self.send('RSSPD', (str(v), str(h)), origin='jog')

    # ---- 接收 -------------------------------------------------------------
    def feed(self, data):
        """收到的字节 → 返回本次解析出的 (原始行, Frame) 列表（给 /ln160/raw 用）。"""
        now = self.clock()
        self.rx_bytes += len(data)
        self.last_rx_at = now
        out = []
        for line in self.splitter.feed(data):
            frame = parse_frame(line)
            if frame is None:
                self.bad_frames += 1
                self._log('rx', printable(line), '校验错')
                continue
            out.append((line, frame))
            self._handle(frame, now)
            self._pump()             # 应答一到就发下一条
        return out

    def _handle(self, f, now):
        p = self.pending
        if f.ack is not None:
            if p is not None and p[0] == f.cmd and p[5] == 'ack':
                self.pending = (f.cmd, p[1], now, p[3], p[4], 'data') if f.ack and f.cmd in WAIT_DATA else None
                ok = f.ack
                msg = 'ACK' if ok else 'NAK %s %s' % (f.error or '', error_text(f.error))
                self._result(f.cmd, ok, msg.strip(), p[3], p[4])
                if not ok and f.cmd == 'MFILD' and f.error != 'E297':
                    self.stream_wanted = False      # 忙（开机整平中等）就留着，看门狗过 2 s 再开
                if not ok and p[3] == 'settings' and self.saving is not None:
                    self._settings_done(False, '%s 没被接受：%s' % (f.cmd, msg.strip()))
            if not (f.cmd == 'MFILD' and f.ack and p is not None and p[3] == 'auto' and self.restarts):
                self._log('rx', f.text)
            return
        if f.cmd == 'MFILD':
            d = parse_mfild(f.fields)
            if d is None:
                self.bad_frames += 1
                return
            self.mfild, self.mfild_at = d, now
            self.mfild_times.append(now)
            while self.mfild_times and now - self.mfild_times[0] > 2.0:
                self.mfild_times.popleft()
            if d['quality'] in GOOD_QUALITY:
                self.valid, self.valid_at = d, now
            elif not hold_last_valid(d):
                self.valid = self.valid_at = None
            if self.model is None and self.info_missed and not self.requeried and d['leveling'] == 0:
                # 连上时仪器还在开机整平、ONUMB 回了忙：数据流起来后补查一次
                self.requeried = True
                self.send('ONUMB', origin='auto')
                self.send('MBATT', origin='auto')
                self.send('OSTNG', origin='auto')
            return
        self._log('rx', f.text)
        if p is not None and p[5] == 'data' and p[0] == f.cmd:
            self.pending = None
        fields = [x.strip() for x in f.fields]
        if fields[:1] == ['OK'] or (len(fields) == 1 and f.error):
            # 操作结果（LSLON/LGLON/LLPON/RSPOS 等）：ACK 之后再报一次
            ok = fields[0] == 'OK'
            self._result(f.cmd, ok, 'OK' if ok else '%s %s' % (f.error, error_text(f.error)), 'instrument')
            if not ok and f.cmd == 'OSTNG' and self.saving is not None:
                self._settings_done(False, 'OSTNG 回读出错：%s %s' % (f.error, error_text(f.error)))
            if ok and f.cmd in ('LGLON', 'LGLOF'):
                self.lights['guide'] = f.cmd == 'LGLON'
            if ok and f.cmd in ('LLPON', 'LLPOF'):
                self.lights['laser'] = f.cmd == 'LLPON'
            return
        if f.cmd == 'MBATT' and fields:
            level = _int(fields[0])
            if level is not None:
                self.battery, self.battery_at = level, now
        elif f.cmd == 'ONUMB' and len(fields) >= 2:
            self.model, self.serial = fields[0], fields[1]
            self.firmware = fields[2:8]
        elif f.cmd == 'OSTNG' and len(fields) >= 2:
            self.ostng = {'buzzer': _int(fields[0]), 'power_off': _int(fields[1])}
            if self.saving is not None:
                want = {'buzzer': self.saving['buzzer'], 'power_off': self.saving['power_off']}
                if self.ostng == want:
                    self._settings_done(True, '参数已写入，回读一致')
                else:
                    self._settings_done(False, '回读不一致（仪器 %s，应为 %s）' % (self.ostng, want))
        elif f.cmd == 'OCOND':
            self.condition = fields[:5]

    # ---- 定时 -------------------------------------------------------------
    def tick(self):
        now = self.clock()
        p = self.pending
        if p is not None and now - p[2] > (ACK_TIMEOUT_S if p[5] == 'ack' else DATA_TIMEOUT_S):
            cmd, _, _, origin, req_id, wait = p
            self.pending = None
            text = '仪器 2 s 没应答' if wait == 'ack' else '仪器回了 ACK 但没回数据'
            if wait == 'ack' or origin == 'app':
                self._result(cmd, False, text, origin, req_id)
            elif cmd == 'ONUMB':
                self.info_missed = True
            self._log('rx', '（%s %s）' % (cmd, '没有应答' if wait == 'ack' else '没回数据'))
            if origin == 'settings' and self.saving is not None:
                self._settings_done(False, '%s：%s' % (cmd, text))
        if self.jog_until is not None:
            capped = now - (self.jog_started or now) > JOG_MAX_S
            if capped or now > self.jog_until:
                self.jog_until = None
                self.jog_hv = (0, 0)
                self.jog_blocked = capped
                self.send('SMOTR', origin='jog', front=True)
                self._log('tx', '（按住转动超过 10 s，自动停转；松手后可再转）' if capped
                          else '（点动 1 s 没续，自动停转）')
        if self.stream_wanted:
            refs = [t for t in (self.mfild_at, self.stream_started_at) if t is not None]
            since = max(refs) if refs else now
            if now - since > MFILD_RESTART_S and now >= self.restart_at and self.pending is None:
                self.restarts += 1
                self.restart_at = now + MFILD_RESTART_S
                self._log('tx', '（%.1f s 没收到测量数据，重发 MFILD）' % (now - since))
                self.send('MFILD', (str(self.rate), str(self.average)), origin='auto')
            if self.last_rx_at is not None and now - self.last_rx_at > SILENT_RECONNECT_S:
                return 'reconnect'
            if self.last_rx_at is None and self.stream_started_at is not None \
                    and now - self.stream_started_at > SILENT_RECONNECT_S:
                return 'reconnect'
        self._pump()
        return None

    # ---- 状态 -------------------------------------------------------------
    def hz(self):
        now = self.clock()
        t = [x for x in self.mfild_times if now - x <= 2.0]
        if len(t) < 2:
            return 0.0
        return round((len(t) - 1) / max(t[-1] - t[0], 1e-3), 1) if now - t[-1] < 1.0 else 0.0

    def status(self):
        now = self.clock()
        m = None
        if self.mfild is not None:
            d = self.mfild
            m = dict(d)
            m['age_s'] = round(now - self.mfild_at, 2)
            if d['v_turns'] is not None:
                m['v_deg'] = round(d['v_turns'] * 360.0, 5)
            if d['h_turns'] is not None:
                m['h_deg'] = round(d['h_turns'] * 360.0, 5)
            if d['distance_m'] is not None and d['v_turns'] is not None and d['h_turns'] is not None:
                x, y, z = polar_to_local(d['distance_m'], d['v_turns'], d['h_turns'])
                m['local'] = [round(x, 4), round(y, 4), round(z, 4)]
            m['error_text'] = [error_text(e) for e in d['errors']]
            m['quality_text'] = QUALITY_TEXT.get(d['quality'], d['quality'])
            m['height_m'] = _height(d)
        last = None
        if self.valid is not None and now - self.valid_at <= HOLD_VALID_S:
            v = self.valid
            last = {'distance_m': v['distance_m'], 'v_deg': round(v['v_turns'] * 360.0, 5),
                    'h_deg': round(v['h_turns'] * 360.0, 5), 'height_m': _height(v),
                    'local': [round(c, 4) for c in polar_to_local(v['distance_m'], v['v_turns'], v['h_turns'])],
                    'quality': v['quality'], 'age_s': round(now - self.valid_at, 2)}
        settings = dict(self.saved)
        if self.ostng is not None:
            settings.update({k: x for k, x in self.ostng.items() if x is not None})
        settings['read'] = self.ostng is not None
        return {
            'stream': self.stream_wanted, 'hz': self.hz(), 'mfild': m,
            'model': self.model, 'serial': self.serial, 'firmware': self.firmware,
            'battery': self.battery,
            'battery_age_s': None if self.battery_at is None else round(now - self.battery_at, 1),
            'settings': settings, 'settings_save': self.settings_save, 'last_valid': last,
            'condition': self.condition, 'lights': dict(self.lights),
            'jog': list(self.jog_hv) if self.jog_until is not None else [0, 0], 'jog_blocked': self.jog_blocked,
            'busy': self.pending[0] if self.pending else None, 'queued': len(self.queue),
            'restarts': self.restarts, 'bad_frames': self.bad_frames,
            'rx_bytes': self.rx_bytes, 'tx_bytes': self.tx_bytes,
            'rx_age_s': None if self.last_rx_at is None else round(now - self.last_rx_at, 2),
            'results': list(self.results), 'log': list(self.log),
        }
