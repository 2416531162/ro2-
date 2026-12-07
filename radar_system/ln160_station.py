"""LN-160 设站：仪器读数（斜距、天顶角、水平角）→ 场地坐标（东、北、高），纯计算，不碰 ROS、不碰蓝牙。

用户定的（2026-12-01）：
- 不用卫星，用全站仪定位；棱镜在喷嘴正上方；画线用全站仪坐标。
- 最常用的是「仪器即原点」：LN-160 架在场地中间，跟踪后不用设站，车开到四根门柱采点就能生成足球场
  （App 的「四门柱建场」）。仪器中心 = (0, 0, 0)，水平角 0 方向当北。
- A/B 控制点设站（C 点可选检核）照搬 LaserLevelControl（terrain/station/StationResection.kt、
  docs/3d-construction-control.md）：仪器换位置重新架设后，场地坐标不变，之前画的线还对得上。
- 坐标系失效规则照搬 LaserLevelControl（ConstructionRuntime.kt），只有一处不同——
  用户 12-01「蓝牙断了再连上，继续用，不要作废」：重连不作废，只把断开了多久记下来给 App 如实提示。
  仍然作废的：收到倾斜（不在补偿范围）或整平的读数、操作员启动 / 停止整平、改仪器参数、操作员停止跟踪、操作员断开。
  失锁不作废（只是不出点）。
- 水平角方向（顺时针 / 逆时针增大）没在真机上核对过：user_rules.TS_LN160_HZ_CLOCKWISE 一个开关改。

坐标约定：方位角从北顺时针（同 LaserLevelControl StationSetup：E = sin(方位)、N = cos(方位)）。
  方位 = 水平角（顺时针时原样，逆时针时取负）+ 水平 0 方向的方位（zero_azimuth_deg）。
  仪器即原点时 zero_azimuth_deg = 0，即水平角 0 方向当北。

控制点采集门槛照搬 LaserLevelControl（docs/3d-construction-control.md「控制点采集仅消费新鲜的只读状态读数……」）：
  锁定、没整平的读数（valid / averaging），至少 10 个独立时刻、静置跨度 ≥ 1.5 s、三维范围 ≤ 5 mm，最长采 10 s；
  两个读数之间断开超过 1 s 重新数。
设站计算（resect）照搬 StationResection.solve：A/B 基线 ≥ 1 m，基线长度差和高程拟合误差 < 5 mm；
  有 C 时 C 到 A、B 的平面距离 ≥ 1 m，C 的平面、高程检核误差 < 5 mm，不过不能应用。
"""
import math

TOLERANCE_M = 0.005            # LaserLevelControl StationResection.TOLERANCE
MIN_BASELINE_M = 1.0
CAPTURE_MIN_SAMPLES = 10
CAPTURE_MIN_SPAN_S = 1.5
CAPTURE_MAX_RANGE_M = 0.005
CAPTURE_TIMEOUT_S = 10.0
CAPTURE_MAX_GAP_S = 1.0
POINT_NAMES = ('A', 'B', 'C')
MAX_ABS_EN = 1e8
MAX_ABS_Z = 1e5

MODE_TEXT = {'none': '没设站', 'instrument': '仪器即原点', 'resection': 'A/B 控制点设站', 'manual': '手工输入设站'}


def _finite(*xs):
    return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in xs)


def instrument_vector(distance_m, v_turns, h_turns, clockwise=True):
    """斜距 + 天顶角 + 水平角（圈）→ 棱镜相对仪器中心的 (东, 北, 高)，水平角 0 方向当北。

    clockwise=True：水平角顺时针增大（俯视），水平角 0.25 圈 = 东；False：逆时针增大，0.25 圈 = 西。"""
    v = v_turns * 2.0 * math.pi
    h = h_turns * 2.0 * math.pi
    if not clockwise:
        h = -h
    hd = distance_m * math.sin(v)
    return hd * math.sin(h), hd * math.cos(h), distance_m * math.cos(v)


class Station:
    """一个设站结果：仪器中心的场地坐标 (east, north, elevation) + 水平角 0 方向的方位（度，从北顺时针）。"""

    __slots__ = ('east', 'north', 'elevation', 'zero_azimuth_deg')

    def __init__(self, east, north, elevation, zero_azimuth_deg):
        if not _finite(east, north, elevation, zero_azimuth_deg):
            raise ValueError('设站数值必须是有限数')
        if abs(east) > MAX_ABS_EN or abs(north) > MAX_ABS_EN or abs(elevation) > MAX_ABS_Z:
            raise ValueError('设站坐标超出范围')
        self.east, self.north, self.elevation = float(east), float(north), float(elevation)
        self.zero_azimuth_deg = float(zero_azimuth_deg) % 360.0

    def locate(self, distance_m, v_turns, h_turns, clockwise=True):
        """一个读数 → 棱镜中心的场地 (东, 北, 高)。"""
        de, dn, dz = instrument_vector(distance_m, v_turns, h_turns, clockwise)
        return self.from_instrument(de, dn, dz)

    def from_instrument(self, de, dn, dz):
        """仪器坐标（水平角 0 当北）→ 场地坐标：绕仪器中心转 zero_azimuth_deg（顺时针）再平移。"""
        a = math.radians(self.zero_azimuth_deg)
        co, si = math.cos(a), math.sin(a)
        return (self.east + de * co + dn * si, self.north + dn * co - de * si, self.elevation + dz)

    def observe(self, point, clockwise=True):
        """locate 的逆：场地里的棱镜中心 (东, 北, 高) → 这台仪器应读到的 (斜距, 天顶角圈, 水平角圈)。仿真、测试用。"""
        de, dn, dz = point[0] - self.east, point[1] - self.north, point[2] - self.elevation
        a = math.radians(self.zero_azimuth_deg)
        co, si = math.cos(a), math.sin(a)
        ie, in_ = de * co - dn * si, dn * co + de * si        # 场地 → 仪器系（水平角 0 当北）
        hd = math.hypot(ie, in_)
        h = math.atan2(ie, in_) / (2.0 * math.pi)
        return math.hypot(hd, dz), math.atan2(hd, dz) / (2.0 * math.pi), (h if clockwise else -h) % 1.0

    def as_dict(self):
        return {'east': round(self.east, 4), 'north': round(self.north, 4), 'elevation': round(self.elevation, 4),
                'zero_azimuth_deg': round(self.zero_azimuth_deg, 5)}

    def __eq__(self, other):
        return isinstance(other, Station) and self.as_dict() == other.as_dict()

    def __repr__(self):
        return 'Station(%s)' % self.as_dict()


INSTRUMENT_ORIGIN = Station(0.0, 0.0, 0.0, 0.0)


def resect(project, local):
    """A/B（可加 C）控制点设站，照搬 LaserLevelControl StationResection.solve（比例固定 1）。

    project：控制点棱镜中心的场地坐标 [(东, 北, 高), ...]（2 或 3 个，A、B、可选 C）；
    local：同顺序、在仪器坐标系（水平角 0 当北）里测到的棱镜中心 [(东, 北, 高), ...]。
    返回 dict：failure（'none' / 'invalid' / 'baseline' / 'fit' / 'check'）、station、各项误差（米，没有为 None）、has_check。"""
    def out(failure, station=None, baseline=None, height=None, ch=None, cv=None, has_check=False):
        return {'failure': failure, 'station': station, 'baseline_error_m': baseline, 'height_fit_error_m': height,
                'check_horizontal_m': ch, 'check_vertical_m': cv, 'has_check': has_check,
                'passed': failure == 'none' and station is not None}

    if not (2 <= len(project) <= 3) or len(local) != len(project):
        return out('invalid')
    for p in list(project) + list(local):
        if len(p) != 3 or not _finite(*p) or abs(p[0]) > MAX_ABS_EN or abs(p[1]) > MAX_ABS_EN or abs(p[2]) > MAX_ABS_Z:
            return out('invalid')
    a, b = project[0], project[1]
    c = project[2] if len(project) == 3 else None
    la, lb = local[0], local[1]

    def dist(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1])

    length, local_length = dist(a, b), dist(la, lb)
    if min(length, local_length) < MIN_BASELINE_M or (c is not None and min(dist(a, c), dist(b, c)) < MIN_BASELINE_M):
        return out('baseline')
    # 方位（从北顺时针）= atan2(东, 北)；仪器系到场地系要顺时针转的角度
    angle = math.atan2(b[0] - a[0], b[1] - a[1]) - math.atan2(lb[0] - la[0], lb[1] - la[1])
    co, si = math.cos(angle), math.sin(angle)

    def rotated(p):
        return (p[0] * co + p[1] * si, p[1] * co - p[0] * si, p[2])

    ra, rb = rotated(la), rotated(lb)
    origin = (((a[0] - ra[0]) + (b[0] - rb[0])) / 2.0, ((a[1] - ra[1]) + (b[1] - rb[1])) / 2.0,
              ((a[2] - la[2]) + (b[2] - lb[2])) / 2.0)
    try:
        station = Station(origin[0], origin[1], origin[2], math.degrees(angle) % 360.0)
    except ValueError:
        return out('invalid')
    baseline = abs(length - local_length)
    height = max(abs(origin[2] + la[2] - a[2]), abs(origin[2] + lb[2] - b[2]))
    ch = cv = None
    if c is not None:
        rc = rotated(local[2])
        ch = math.hypot(origin[0] + rc[0] - c[0], origin[1] + rc[1] - c[1])
        cv = abs(origin[2] + rc[2] - c[2])
    if baseline >= TOLERANCE_M or height >= TOLERANCE_M:
        failure = 'fit'
    elif c is not None and (ch >= TOLERANCE_M or cv >= TOLERANCE_M):
        failure = 'check'
    else:
        failure = 'none'
    return out(failure, station, baseline, height, ch, cv, c is not None)


FAILURE_TEXT = {
    'invalid': '控制点坐标或观测值无效',
    'baseline': 'A、B 基线不足 1 m（或 C 离 A、B 不足 1 m）',
    'fit': 'A/B 拟合误差超过 5 mm，请核对已知坐标、棱镜高和对中后重采',
    'check': 'C 点检核超过 5 mm，不能应用；请重采 C 或核对后清除 C',
}


class Capture:
    """一个控制点的静置采集（照搬 LaserLevelControl 的门槛，见模块说明）。add() 喂仪器系 (东, 北, 高)。"""

    def __init__(self, point, started):
        self.point = point
        self.started = started
        self.samples = []           # [(时刻, 东, 北, 高)]
        self.state = 'capturing'    # capturing / done / failed
        self.message = '采集中，棱镜保持静止'
        self.result = None          # 平均后的仪器系 (东, 北, 高)
        self.range_m = None

    def _range(self, samples):
        if not samples:
            return 0.0
        return max(max(s[i] for s in samples) - min(s[i] for s in samples) for i in (1, 2, 3))

    def add(self, t, de, dn, dz):
        if self.state != 'capturing':
            return
        if self.samples and t - self.samples[-1][0] > CAPTURE_MAX_GAP_S:
            self.samples = []                       # 断开超过 1 s：不跨缺口，重新数
        if self.samples and t <= self.samples[-1][0]:
            return                                  # 同一时刻的重复读数不算新样本
        self.samples.append((t, de, dn, dz))
        while len(self.samples) > 1 and self._range(self.samples) > CAPTURE_MAX_RANGE_M:
            self.samples.pop(0)                     # 动了：从还静止的那一段重新算
        self.range_m = self._range(self.samples)
        span = self.samples[-1][0] - self.samples[0][0]
        if len(self.samples) >= CAPTURE_MIN_SAMPLES and span >= CAPTURE_MIN_SPAN_S:
            n = len(self.samples)
            self.result = tuple(sum(s[i] for s in self.samples) / n for i in (1, 2, 3))
            self.state, self.message = 'done', '已采集（%d 个读数，静置 %.1f s，范围 %.1f mm）' % (
                n, span, self.range_m * 1000.0)

    def tick(self, now):
        if self.state == 'capturing' and now - self.started > CAPTURE_TIMEOUT_S:
            self.state = 'failed'
            self.message = '10 s 内没有采到 10 个静止读数（≥1.5 s、范围 ≤5 mm），请让棱镜静止后重采'

    def status(self, now):
        span = self.samples[-1][0] - self.samples[0][0] if self.samples else 0.0
        return {'point': self.point, 'state': self.state, 'message': self.message, 'samples': len(self.samples),
                'span_s': round(span, 2), 'range_mm': None if self.range_m is None else round(self.range_m * 1000, 1),
                'elapsed_s': round(now - self.started, 1),
                'local': None if self.result is None else [round(x, 4) for x in self.result]}


def validate_known(d):
    """App 填的控制点已知值 → dict；不合规抛 ValueError（中文原因）。east/north/z 是标志点，prism_height 是标志到棱镜中心。"""
    if not isinstance(d, dict):
        raise ValueError('控制点必须是对象')
    out = {}
    for key, name, lim in (('east', '东', MAX_ABS_EN), ('north', '北', MAX_ABS_EN), ('z', '高程', MAX_ABS_Z),
                           ('prism_height', '棱镜高', 10.0)):
        v = d.get(key)
        if not _finite(v) or abs(v) > lim:
            raise ValueError('控制点%s必须是有限数' % name)
        out[key] = float(v)
    return out


GOOD_QUALITY = ('valid', 'averaging')       # 同 ln160.GOOD_QUALITY（用户：只有 valid / averaging 能出定位）
INTERRUPTED_QUALITY = {'tilt': '仪器倾斜超出补偿范围', 'leveling': '仪器在整平'}
INTERRUPTED_EVENTS = {'leveling': '操作员启动或停止了整平', 'stop_tracking': '操作员停止了跟踪',
                      'disconnect': '操作员断开了全站仪'}
LEGACY_INTERRUPTION_REASONS = set(INTERRUPTED_QUALITY.values()) | set(INTERRUPTED_EVENTS.values())


class StationManager:
    """车端设站状态：当前坐标系（模式、设站值、是否有效、失效原因）、控制点草稿和采集、断开记录、存盘。

    在 ln160 节点的蓝牙线程里用（单线程）：
      on_mfild(d, t_mono, t_wall) → 有效读数且坐标系有效时返回场地点 dict，否则 None；
      command(msg, now) → (ok, 说明)；operator_event(kind) → 操作员动作导致作废；
      connected(now) / disconnected(now) → 记断开时长（不作废，用户 12-01）；
      status(now) → 给 /ln160/status 的 station 段。
    存盘 path（JSON）：模式、设站值、有效与否和原因、控制点已知值；观测值不存（照搬 LaserLevelControl）。"""

    def __init__(self, path=None, clockwise=True, qualities=GOOD_QUALITY, save=None, load=None):
        self.path = path
        self.clockwise = bool(clockwise)
        self.qualities = tuple(qualities)
        self._save_file = save or _save_json
        self.mode = 'none'
        self.station = None
        self.valid = False
        self.reason = '还没设站'
        self.applied_at = None          # 墙钟时刻
        self.generation = 0             # 每次应用 / 作废 +1：场地点带上，下游能看出坐标系换过
        self.known = {}                 # 'A'/'B'/'C' → validate_known 的 dict
        self.observed = {}              # 'A'/'B'/'C' → 仪器系 (东, 北, 高)
        self.capture = None
        self.disconnected_at = None     # 单调时刻；None = 连着或从没连过
        self.gap = None                 # 坐标系有效期间最近一次断开：{'seconds', 'at'(墙钟), 'kind'}
        self.points = 0
        state = (load or _load_json)(path) if path else None
        if isinstance(state, dict):
            self._restore(state)

    # ---- 存盘 --------------------------------------------------------------
    def _restore(self, d):
        recovered = False
        try:
            mode = d.get('mode')
            if mode in ('instrument', 'resection', 'manual'):
                s = d.get('station') or {}
                self.station = Station(s['east'], s['north'], s['elevation'], s['zero_azimuth_deg'])
                self.mode = mode
                self.valid = bool(d.get('valid'))
                self.reason = None if self.valid else str(d.get('reason') or '坐标系已失效')[:120]
                self.applied_at = d.get('applied_at') if _finite(d.get('applied_at')) else None
                if not self.valid and self.applied_at is not None and self.reason in LEGACY_INTERRUPTION_REASONS:
                    # 保留旧版本因测量中断作废的原点、方向和坐标系标识。
                    self.valid, self.reason = True, None
                    recovered = True
                if self.valid:
                    # 车端重启（节点重启）同蓝牙断开：不作废，但这段时间仪器怎样车上不知道，如实提示
                    self.gap = {'seconds': None, 'at': None, 'kind': 'restart'}
        except (KeyError, TypeError, ValueError, AttributeError):
            self.mode, self.station, self.valid, self.reason = 'none', None, False, '还没设站'
        known = d.get('known')
        if isinstance(known, dict):
            for name in POINT_NAMES:
                try:
                    self.known[name] = validate_known(known.get(name))
                except ValueError:
                    pass
        if recovered:
            self._save()

    def _save(self):
        if not self.path:
            return
        self._save_file(self.path, {
            'mode': self.mode, 'station': None if self.station is None else self.station.as_dict(),
            'valid': self.valid, 'reason': self.reason, 'applied_at': self.applied_at, 'known': self.known,
            'hz_clockwise': self.clockwise})

    # ---- 坐标系 ------------------------------------------------------------
    def _apply(self, mode, station, wall):
        self.mode, self.station, self.valid, self.reason = mode, station, True, None
        self.applied_at = wall
        self.generation += 1
        self.gap = None
        self.capture = None
        self._save()

    def interrupt_capture(self, reason):
        self.observed.clear()
        if self.capture is not None and self.capture.state == 'capturing':
            self.capture.state, self.capture.message = 'failed', '采集被打断：%s' % reason

    def invalidate(self, reason):
        """换仪器或测量参数变化时，作废坐标系和本次观测。"""
        self.interrupt_capture(reason)
        if not self.valid:
            return False
        self.valid = False
        self.reason = reason
        self.generation += 1
        self._save()
        return True

    def operator_event(self, kind):
        """返回操作员动作是否让已应用的坐标系失效。"""
        if kind == 'settings':
            return self.invalidate('改了仪器参数')
        if kind in INTERRUPTED_EVENTS:
            self.interrupt_capture(INTERRUPTED_EVENTS[kind])
        return False

    def connected(self, now, wall=None):
        """蓝牙连上：断开期间不作废（用户 12-01），只记下断开了多久给 App 提示「期间仪器状态未知」。
        观测值和进行中的采集照搬 LaserLevelControl 作废（重连后要重采控制点）。"""
        if self.disconnected_at is not None and self.valid:
            self.gap = {'seconds': round(now - self.disconnected_at, 1), 'at': wall, 'kind': 'bluetooth'}
        self.disconnected_at = None

    def disconnected(self, now):
        if self.disconnected_at is None:
            self.disconnected_at = now
        self.interrupt_capture('蓝牙断开')

    # ---- 读数 --------------------------------------------------------------
    def on_mfild(self, d, t_mono, t_wall):
        """一帧 MFILD（ln160.parse_mfild 的 dict）。倾斜或整平时暂停采集并保留坐标系；有效读数继续喂采集。
        坐标系有效且读数能用时返回场地点，否则 None（失锁、倾斜、整平、仪器报错都不出点，不沿用上一点）。"""
        if not d:
            return None
        q = d.get('quality')
        if q in INTERRUPTED_QUALITY:
            self.interrupt_capture(INTERRUPTED_QUALITY[q])
            return None
        if q not in self.qualities:
            return None
        if not _finite(d.get('distance_m'), d.get('v_turns'), d.get('h_turns')):
            return None
        de, dn, dz = instrument_vector(d['distance_m'], d['v_turns'], d['h_turns'], self.clockwise)
        if self.capture is not None:
            self.capture.add(t_mono, de, dn, dz)
            if self.capture.state == 'done' and self.capture.point not in self.observed:
                self.observed[self.capture.point] = self.capture.result
        if not self.valid or self.station is None:
            return None
        e, n, z = self.station.from_instrument(de, dn, dz)
        self.points += 1
        return {'t': round(t_wall, 4), 't_mono': t_mono, 'east': e, 'north': n, 'z': z, 'quality': q,
                'mode': self.mode, 'generation': self.generation,
                # 这套坐标系是哪次设站应用的（墙钟，随设站存盘，节点重启不变）：任务层看它变了就清掉旧车头。
                # generation 不存盘、作废也加，不能当这个用
                'frame': self.applied_at}

    def tick(self, now):
        if self.capture is not None:
            self.capture.tick(now)

    # ---- App 指令 ----------------------------------------------------------
    def solution(self):
        """A、B 都采到时的设站计算结果（有 C 观测和已知值时带检核），否则 None。"""
        names = [n for n in POINT_NAMES if n in self.known and n in self.observed]
        if 'A' not in names or 'B' not in names:
            return None
        names = ['A', 'B'] + (['C'] if 'C' in names else [])
        project = [(self.known[n]['east'], self.known[n]['north'], self.known[n]['z'] + self.known[n]['prism_height'])
                   for n in names]
        return resect(project, [self.observed[n] for n in names])

    def command(self, msg, now, wall, connected=True):
        """App 的设站指令（ln160 op 'station'，action 见下）→ (ok, 说明)。"""
        action = msg.get('action')
        if action == 'auto_origin':
            if not connected or self.mode != 'none' or self.capture is not None or self.known:
                return False, '已有坐标系或正在设站'
            self._apply('instrument', INSTRUMENT_ORIGIN, wall)
            return True, '已用仪器作为采点坐标原点'
        if action == 'origin':
            # 仪器即原点：仪器中心 (0, 0, 0)，水平角 0 方向当北
            self._apply('instrument', INSTRUMENT_ORIGIN, wall)
            return True, '已设为仪器即原点（水平角 0 方向当北）；之前在别的坐标系采的点不再对得上'
        if action == 'manual':
            try:
                s = Station(msg.get('east'), msg.get('north'), msg.get('elevation'), msg.get('zero_azimuth_deg'))
            except ValueError as exc:
                return False, str(exc)
            self._apply('manual', s, wall)
            return True, '已应用手工设站'
        if action == 'known':
            name = msg.get('point')
            if name not in POINT_NAMES:
                return False, '控制点只能是 A、B、C'
            try:
                k = validate_known(msg)
            except ValueError as exc:
                return False, str(exc)
            if self.known.get(name) != k:
                self.known[name] = k
                self.observed.pop(name, None)       # 改了已知值：这个点的旧采集作废（照搬）
                self._save()
            return True, '已记下控制点 %s' % name
        if action == 'clear_point':
            name = msg.get('point')
            if name not in POINT_NAMES:
                return False, '控制点只能是 A、B、C'
            self.known.pop(name, None)
            self.observed.pop(name, None)
            self._save()
            return True, '已清除控制点 %s' % name
        if action == 'capture':
            name = msg.get('point')
            if name not in POINT_NAMES:
                return False, '控制点只能是 A、B、C'
            if not connected:
                return False, '全站仪没连上'
            if name not in self.known:
                return False, '先填控制点 %s 的已知坐标和棱镜高' % name
            self.observed.pop(name, None)
            self.capture = Capture(name, now)
            return True, '开始采集控制点 %s' % name
        if action == 'cancel':
            if self.capture is not None and self.capture.state == 'capturing':
                self.capture.state, self.capture.message = 'failed', '已取消'
            return True, '已取消采集'
        if action == 'apply':
            r = self.solution()
            if r is None:
                return False, '先采集 A、B 两个控制点'
            if not r['passed']:
                return False, FAILURE_TEXT.get(r['failure'], '设站计算没通过')
            self._apply('resection', r['station'], wall)
            return True, '已应用 A/B 设站' + ('（C 点检核通过）' if r['has_check'] else '（没有 C 点独立检核）')
        return False, '不认识的设站操作'

    # ---- 状态 --------------------------------------------------------------
    def status(self, now):
        r = self.solution()
        sol = None
        if r is not None:
            def mm(x):
                return None if x is None else round(x * 1000.0, 1)
            sol = {'failure': r['failure'], 'passed': r['passed'], 'text': FAILURE_TEXT.get(r['failure']),
                   'has_check': r['has_check'], 'baseline_mm': mm(r['baseline_error_m']),
                   'height_fit_mm': mm(r['height_fit_error_m']), 'check_horizontal_mm': mm(r['check_horizontal_m']),
                   'check_vertical_mm': mm(r['check_vertical_m']),
                   'station': None if r['station'] is None else r['station'].as_dict()}
        return {
            'mode': self.mode, 'mode_text': MODE_TEXT[self.mode], 'valid': self.valid, 'reason': self.reason,
            'station': None if self.station is None else self.station.as_dict(),
            'applied_at': self.applied_at, 'generation': self.generation, 'hz_clockwise': self.clockwise,
            'gap': self.gap,
            'disconnected_s': None if self.disconnected_at is None else round(now - self.disconnected_at, 1),
            'known': self.known, 'observed': {k: [round(x, 4) for x in v] for k, v in self.observed.items()},
            'capture': None if self.capture is None else self.capture.status(now),
            'solution': sol, 'points': self.points,
        }


def _load_json(path):
    import json
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _save_json(path, data):
    import json
    import os
    try:
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False)
        os.replace(tmp, path)
    except OSError:
        pass
