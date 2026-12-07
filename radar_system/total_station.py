"""全站仪定位（user_rules.POSITION_SOURCE = 'total_station'，2026-11-29 用户「加个功能，不用卫星，用全站仪，棱镜在喷嘴的上方」）。

用户定的：全站仪经蓝牙 SPP 连车；画线用全站仪本地坐标；车上完全不用卫星；型号先不管，先做「拿到 xyz 怎么用」。

做法：全站仪测到的棱镜坐标当成一根毫米级的单天线，换成和卫星接收机一样的定位消息（/gnss/raw 的 kind 'fix'，
字段同 um982.Um982Stream），交给原来的任务层和融合，控制、路线规划、作业记录都不用改：
- 坐标：全站仪 (0, 0) 就是车的定位原点（user_rules.TS_ORIGIN_*，line_node 启动时 set_origin），
  车的本地坐标（东、北，米）= 全站仪坐标（按 TS_AXES 认哪个数是东、哪个是北）。消息里的经纬度是把这对东、北
  用融合同一个本地坐标系（gnss_fusion._Frame，ECEF 切平面）反算出来的，融合再换回来是原样（毫米以下），
  只是为了沿用原来按经纬度的接口和存盘
- 时刻：收到时刻减 TS_LATENCY_S 当测量时刻
- 精度：σ 按 TS_SIGMA_M；全站仪没有卫星数，按 TS_SATS_EQUIV 填，让卫星数门槛不起作用；解类型填固定解；
  单天线（antenna_mode 'single'）、PDOP 1（单天线 PDOP ≥ 3 不用的规矩对全站仪不起作用）
- 棱镜在喷头正上方：杠杆臂（TS_PRISM_XY）和棱镜高（TS_PRISM_HEIGHT_M，倾斜补偿用）是融合配置的事，
  见 line_node.total_station_config
- 车头：全站仪只给位置。和单天线一样，车头 = IMU 航向 + 偏移，偏移按棱镜走过的轨迹定、修（gnss_fusion._imu_course）

一行文本怎么认（parse_point）：逗号、分号、空白、制表符、等号隔开的数，取前三个能转成数的（跳过 TS_SKIP_NUMBERS 个，
比如行首是点号）；带 NMEA 那样的 *校验 去掉。型号定了再换成它的协议（Leica GeoCOM、GSI 等）。纯计算，不碰 ROS。"""
import math
import re
from dataclasses import dataclass

import user_rules as rules
from gnss_fusion import _Frame

MAX_ABS_M = 1e6          # 坐标绝对值超过这么多不像全站仪本地坐标（多半是读错位、乱码），丢掉
MAX_LINE = 512           # 一直不换行的乱数据：缓冲超过这么长清掉


@dataclass(frozen=True)
class TsConfig:
    axes: str = rules.TS_AXES
    origin_lat: float = rules.TS_ORIGIN_LAT
    origin_lon: float = rules.TS_ORIGIN_LON
    origin_height_m: float = rules.TS_ORIGIN_HEIGHT_M
    latency_s: float = rules.TS_LATENCY_S
    sigma_m: float = rules.TS_SIGMA_M
    sigma_up_m: float = rules.TS_SIGMA_UP_M
    sats: int = rules.TS_SATS_EQUIV
    skip_numbers: int = 0

    def __post_init__(self):
        if self.axes not in ('NE', 'EN'):
            raise ValueError("全站仪坐标轴 TS_AXES 只能是 'NE' 或 'EN'")
        for name in ('latency_s', 'sigma_m', 'sigma_up_m'):
            v = getattr(self, name)
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError(name + ' 必须是有限非负数')
        if not (self.sigma_m > 0.0 and self.sigma_up_m > 0.0):
            raise ValueError('全站仪精度 σ 必须大于 0')
        if not (isinstance(self.skip_numbers, int) and self.skip_numbers >= 0):
            raise ValueError('skip_numbers 必须是非负整数')


_SPLIT = re.compile(r'[,;=\s]+')


def parse_point(line, skip=0):
    """一行文本 → 全站仪坐标 (a, b, z)：按出现顺序的前三个数（先跳过 skip 个）；a、b 哪个是东哪个是北看 TS_AXES。
    认不出、不到三个数、不是有限数、绝对值太大返回 None。"""
    if isinstance(line, bytes):
        line = line.decode('ascii', 'ignore')
    text = line.split('*', 1)[0]                     # NMEA 那样的校验和
    numbers = []
    for token in _SPLIT.split(text.strip()):
        try:
            v = float(token)
        except ValueError:
            continue                                  # 标记、点名、单位（'N'、'PT12'、'm'）
        if not math.isfinite(v):
            return None
        numbers.append(v)
    numbers = numbers[skip:]
    if len(numbers) < 3:
        return None
    a, b, z = numbers[:3]
    if max(abs(a), abs(b), abs(z)) > MAX_ABS_M:
        return None
    return a, b, z


def east_north(a, b, axes):
    """全站仪前两个数 → 车的本地 (东, 北)。'NE'：a 是北、b 是东；'EN'：a 是东、b 是北。"""
    return (b, a) if axes == 'NE' else (a, b)


class TotalStationStream:
    """全站仪字节流 → /gnss/raw 定位消息。feed(数据, 收到时刻) 返回这次凑出的完整行换成的消息列表（同 Um982Stream.feed）。"""

    def __init__(self, config=None):
        self.config = config or TsConfig()
        c = self.config
        self.frame = _Frame(c.origin_lat, c.origin_lon, c.origin_height_m)
        self._buf = b''
        self.points = 0
        self.bad_lines = 0
        self.last_point = None        # (收到时刻, 东, 北, 高)

    def feed(self, data, t_rx):
        if not data:
            return []
        self._buf += data
        out = []
        while True:
            cut = min((i for i in (self._buf.find(b'\n'), self._buf.find(b'\r')) if i >= 0), default=-1)
            if cut < 0:
                break
            line, self._buf = self._buf[:cut], self._buf[cut + 1:]
            if not line.strip():
                continue
            m = self.line(line, t_rx)
            if m is None:
                self.bad_lines += 1
            else:
                out.append(m)
        if len(self._buf) > MAX_LINE:
            self._buf = b''
            self.bad_lines += 1
        return out

    def line(self, line, t_rx):
        """一行 → 定位消息；认不出返回 None。"""
        p = parse_point(line, self.config.skip_numbers)
        if p is None:
            return None
        return self.message(*p, t_rx=t_rx)

    def message(self, a, b, z, t_rx):
        """全站仪坐标 (a, b, 高程) → 和 um982 主天线定位同样字段的消息（lat/lon 是本地东北反算的，见模块说明）。"""
        e, n = east_north(a, b, self.config.axes)
        return self.message_en(e, n, z, t_rx, raw=(a, b))

    def message_en(self, e, n, z, t_rx, raw=None):
        """场地坐标 (东, 北, 高) → 定位消息。LN-160 走这条（ln160 节点已按设站换算成东、北，不看 TS_AXES）。"""
        c = self.config
        a, b = raw if raw is not None else (e, n)
        lat, lon = self.frame.geodetic(e, n)
        self.points += 1
        self.last_point = (t_rx, e, n, z)
        return dict(kind='fix', t=t_rx - c.latency_s, t_rx=t_rx, antenna=1, source='TOTAL_STATION',
                    lat=lat, lon=lon, height=c.origin_height_m + z, sol='NARROW_INT', status='SOL_COMPUTED',
                    sigma_n=c.sigma_m, sigma_e=c.sigma_m, sigma_u=c.sigma_up_m, diff_age=0.0,
                    sats=c.sats, sats_tracked=c.sats, antenna_mode='single', pdop=1.0, pdop_ok=True,
                    position_variance_scale=1.0, integrity=None,
                    total_station=dict(a=a, b=b, z=z, east=e, north=n))

    def status(self, now):
        """给 /gnss/status：收到多少点、坏行数、最近一点多久以前、坐标。"""
        lp = self.last_point
        return dict(source='total_station', points=self.points, bad_lines=self.bad_lines,
                    age_s=None if lp is None else round(now - lp[0], 3),
                    east=None if lp is None else round(lp[1], 4), north=None if lp is None else round(lp[2], 4),
                    height=None if lp is None else round(lp[3], 4), axes=self.config.axes,
                    latency_s=self.config.latency_s)


def ln160_summary(s, now_wall):
    """ln160 节点的 /ln160/status → 全站仪定位关心的几项（给 /gnss/status 和开始作业检查）。s 为 None 时 None。"""
    if not isinstance(s, dict):
        return None
    m = s.get('mfild') if isinstance(s.get('mfild'), dict) else {}
    st = s.get('station') if isinstance(s.get('station'), dict) else {}
    t = s.get('t')
    return {
        'state': s.get('state'), 'error': s.get('error'),
        'status_age_s': round(now_wall - t, 2) if isinstance(t, (int, float)) else None,
        'hz': s.get('hz'), 'quality': m.get('quality'), 'quality_text': m.get('quality_text'),
        'tracking': m.get('tracking'), 'mfild_age_s': m.get('age_s'),
        'station': {k: st.get(k) for k in ('mode', 'mode_text', 'valid', 'reason', 'station', 'generation',
                                           'hz_clockwise', 'gap', 'disconnected_s', 'applied_at')},
    }


LOCK_TEXT = {'tracking_lost': '棱镜失锁（仪器在搜索）', 'not_tracking': '仪器没在跟踪', 'rotating': '仪器在转动',
             'tilt': '仪器倾斜超出补偿范围', 'leveling': '仪器在整平', 'no_distance': '没有斜距',
             'waiting_distance': '斜距还没刷新', 'out_of_range': '斜距超出 0.9–130 m', 'angle_range': '竖直角超范围',
             'error': '仪器报错'}


def start_problem(summary, point_age_s, max_age_s, good=('valid', 'averaging'), status_max_age_s=2.0):
    """全站仪模式能不能开始作业（用户 12-01：没设站、没锁定棱镜、数据超过 2 s 没更新都不能开始，App 如实说明原因）。
    summary：ln160_summary 的结果（None = 没收到 ln160 节点的状态）；point_age_s：最近一个定位点多久以前（None = 没有）。
    能开始返回 None，否则返回给操作员看的原因。"""
    if summary is None:
        return '全站仪节点（ln160）没运行，收不到全站仪状态'
    age = summary.get('status_age_s')
    if age is None or age > status_max_age_s or age < -5.0:
        return '全站仪节点（ln160）状态 %s 没更新' % ('很久' if age is None else '%.1f s' % age)
    if summary.get('state') != 'connected':
        why = summary.get('error')
        return '全站仪没连上' + ('：%s' % why if why else '')
    st = summary.get('station') or {}
    if not st.get('valid'):
        if st.get('mode') in (None, 'none'):
            return '还没设站：在全站仪页选「仪器即原点」或做 A/B 控制点设站'
        return '坐标系已失效（%s），需重新设站；之前采的门柱和生成的场地也要重新采' % (st.get('reason') or '原因未知')
    q = summary.get('quality')
    if q not in good:
        return '没锁定棱镜：%s' % LOCK_TEXT.get(q, summary.get('quality_text') or '没有测量数据')
    if point_age_s is None:
        return '还没收到全站仪定位点'
    if point_age_s > max_age_s:
        return '全站仪数据 %.1f s 没更新（超过 %.0f s 不能开始）' % (point_age_s, max_age_s)
    return None


class JumpGate:
    """全站仪点的跳变检查（user_rules.TS_JUMP_*，用户 12-02）：和上一个用了的点比，水平位移超过
    speed ×（测量时刻之差 + slack）+ margin 的点丢掉。坐标系换了（generation 变）重新开始。纯计算。"""

    def __init__(self, speed_mps=None, margin_m=None, slack_s=None):
        self.speed = rules.TS_JUMP_SPEED_MPS if speed_mps is None else speed_mps
        self.margin = rules.TS_JUMP_MARGIN_M if margin_m is None else margin_m
        self.slack = rules.TS_JUMP_SLACK_S if slack_s is None else slack_s
        self.last = None            # (测量时刻, 东, 北, generation)
        self.rejected = 0
        self.last_rejected = None   # (测量时刻, 跳了多少米)

    def accept(self, t, e, n, generation=None):
        """这个点能不能用；能用就记成新的「上一个点」。"""
        last = self.last
        if last is not None and generation == last[3]:
            dt = max(0.0, t - last[0])
            jump = math.hypot(e - last[1], n - last[2])
            if jump > self.speed * (dt + self.slack) + self.margin:
                self.rejected += 1
                self.last_rejected = (t, round(jump, 3))
                return False
        self.last = (t, e, n, generation)
        return True

    def status(self):
        return {'rejected': self.rejected, 'speed_mps': self.speed, 'margin_m': self.margin, 'slack_s': self.slack,
                'last_rejected_jump_m': None if self.last_rejected is None else self.last_rejected[1]}
