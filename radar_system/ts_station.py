"""全站仪设站：把 LN-160 的读数（斜距、天顶角、水平角）换成场地坐标（东、北、高），给车定位用。

2026-12-01 用户定的：不用卫星，用全站仪定位；棱镜在喷嘴正上方；全站仪经车的蓝牙 SPP 连车；画线用全站仪坐标。
仪器只有一条蓝牙连接，由 ln160 节点连；本模块挂在 ln160 节点里（纯计算 + 一个设站状态机，不碰 ROS、不碰蓝牙），
ln160 节点每收到一帧 MFILD 就调 StationKeeper.on_mfild，读数有效且设站有效时得到一个场地坐标点，发 /ln160/field，
total_station_node（user_rules.TS_INPUT = 'ln160'）订阅它，换成融合用的定位消息。

坐标约定
- 仪器坐标（同 ln160.polar_to_local、/ln160/point）：原点仪器中心，x 指水平角 0 方向，y 在 x 左边，z 向上，米。
  水平角往哪边增大由 user_rules.TS_HA_CLOCKWISE 定（默认顺时针，**真机还没核对**，反了只改这一项）。
- 场地坐标：东 E、北 N、高 H，米。
- 设站 = 仪器中心在场地里的位置 (E0, N0, H0) + 水平角 0 方向的方位角 θ（从北顺时针，弧度）：
      E = E0 + x·sinθ − y·cosθ
      N = N0 + x·cosθ + y·sinθ
      H = H0 + z
  点出来的是棱镜中心；车上棱镜离地高、杠杆臂、倾斜补偿是融合的事（line_node.total_station_config）。

两种设站
1. 仪器即原点（station_origin）：E0 = N0 = H0 = 0，θ = 0（水平角 0 方向当北）。先跑通全链路用；
   仪器一挪、一关机（水平角 0 会变），之前画的线就对不上了。
2. A/B 控制点设站（station_point A、B → station_solve，可选 station_check C）：在两个已知场地坐标的控制点上立棱镜杆，
   各测一下（取 TS_STATION_CAPTURE_S 内的有效读数平均），按两点算 θ 和 (E0, N0, H0)。仪器换位置重新架设后场地坐标不变。
   检核：A、B 两点间水平距离「场地 − 实测」不超过 TS_STATION_AB_TOL_M；两点算出的仪器高差不超过 TS_STATION_HEIGHT_TOL_M；
   C 点（可选）实测与已知的水平差不超过 TS_STATION_CHECK_TOL_M。
   **算法是按几何关系自己写的，LaserLevelControl 的 StationResection.kt 原文这里拿不到，没逐条对过**，
   限差也是先定的，等对过原文、和用户确认后再改 user_rules。

设站什么时候作废（user_rules.TS_STATION_INVALIDATE，**规则待用户确认**，先按最保守的）：
- 'reconnect'：和仪器的蓝牙连接换了一条（断线重连、节点重启、仪器关机重开——关机后水平角 0 会变）；
- 'leveling'：仪器开始整平（被碰了、重新整平）；
- 'tilt'：仪器倾斜超出补偿范围（被碰、脚架沉降）。
作废后不出点，开始作业被拦下，App 上显示原因，要重新设站。设站结果存 ~/rtk/ln160_station.json（作废的也存，
带原因，A/B 已知坐标留着方便重测）。
"""
import json
import math
import os
import time

import user_rules as rules

GOOD_QUALITY = ('valid', 'averaging')      # 同 ln160.GOOD_QUALITY（照搬 LaserLevelControl）：只有这两种能用
METHOD_TEXT = {'origin': '仪器即原点', 'ab': 'A/B 控制点设站'}
INVALIDATE_TEXT = {'reconnect': '和全站仪的连接断过（重连、仪器重启后水平角 0 可能变了）',
                   'leveling': '全站仪重新整平了（可能被碰过）',
                   'tilt': '全站仪倾斜超出补偿范围（可能被碰过）'}


# ---------------------------------------------------------------------------
# 换算
# ---------------------------------------------------------------------------
def instrument_xyz(distance_m, v_turns, h_turns, clockwise=None):
    """斜距 + 天顶角 + 水平角（圈，1.0 = 360°）→ 仪器坐标 (x, y, z)，米（就是 ln160.polar_to_local，换算只有一处）。
    clockwise：水平角是不是顺时针增大（从上往下看）；None 按 user_rules.TS_HA_CLOCKWISE。"""
    import ln160
    return ln160.polar_to_local(distance_m, v_turns, h_turns, clockwise)


def locate(station, x, y, z):
    """仪器坐标 → 场地 (E, N, H)。station 要有 e0、n0、h0、theta（弧度）。"""
    c, s = math.cos(station['theta']), math.sin(station['theta'])
    return (station['e0'] + x * s - y * c,
            station['n0'] + x * c + y * s,
            station['h0'] + z)


def origin_station():
    """仪器即原点：仪器中心 (0, 0, 0)，水平角 0 方向当北。"""
    return dict(method='origin', e0=0.0, n0=0.0, h0=0.0, theta=0.0)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def resect_ab(a_field, b_field, a_meas, b_meas, a_pole_m=0.0, b_pole_m=0.0,
              ab_tol_m=None, height_tol_m=None, min_ab_m=None):
    """A/B 两个控制点设站。
    a_field / b_field：控制点（地面点）的场地 (E, N, H)；a_meas / b_meas：立在上面的棱镜在仪器坐标里的 (x, y, z)；
    a_pole_m / b_pole_m：棱镜杆高（棱镜中心离地面点多高）。
    返回 (设站 dict, 检核 dict)；不合格抛 ValueError（中文原因）。"""
    ab_tol_m = rules.TS_STATION_AB_TOL_M if ab_tol_m is None else ab_tol_m
    height_tol_m = rules.TS_STATION_HEIGHT_TOL_M if height_tol_m is None else height_tol_m
    min_ab_m = rules.TS_STATION_MIN_AB_M if min_ab_m is None else min_ab_m
    de, dn = b_field[0] - a_field[0], b_field[1] - a_field[1]
    dx, dy = b_meas[0] - a_meas[0], b_meas[1] - a_meas[1]
    d_field, d_meas = math.hypot(de, dn), math.hypot(dx, dy)
    if d_field < min_ab_m:
        raise ValueError('A、B 两点离得太近（%.2f m），至少要 %.1f m' % (d_field, min_ab_m))
    if d_meas < min_ab_m:
        raise ValueError('实测 A、B 两点离得太近（%.2f m），是不是两次测的是同一个点' % d_meas)
    ab_error = d_meas - d_field
    if abs(ab_error) > ab_tol_m:
        raise ValueError('A、B 间距对不上：已知 %.3f m，实测 %.3f m，差 %.1f mm（限 %.0f mm）。'
                         '检查控制点坐标、棱镜是否对中、A/B 是否测反'
                         % (d_field, d_meas, ab_error * 1000, ab_tol_m * 1000))
    # 方位角：场地里 A→B 从北顺时针；仪器里 A→B 从水平角 0 方向顺时针（y 在左，所以是 atan2(−dy, dx)）
    theta = _wrap(math.atan2(de, dn) - math.atan2(-dy, dx))
    c, s = math.cos(theta), math.sin(theta)
    e0s, n0s = [], []
    for f, m in ((a_field, a_meas), (b_field, b_meas)):
        e0s.append(f[0] - (m[0] * s - m[1] * c))
        n0s.append(f[1] - (m[0] * c + m[1] * s))
    h_a = a_field[2] + a_pole_m - a_meas[2]
    h_b = b_field[2] + b_pole_m - b_meas[2]
    if abs(h_a - h_b) > height_tol_m:
        raise ValueError('A、B 算出的仪器高差 %.1f mm（限 %.0f mm）：检查控制点高程和棱镜杆高'
                         % ((h_a - h_b) * 1000, height_tol_m * 1000))
    station = dict(method='ab', e0=sum(e0s) / 2, n0=sum(n0s) / 2, h0=(h_a + h_b) / 2, theta=theta)
    check = dict(ab_field_m=round(d_field, 4), ab_measured_m=round(d_meas, 4), ab_error_mm=round(ab_error * 1000, 1),
                 height_spread_mm=round((h_a - h_b) * 1000, 1))
    return station, check


def check_point(station, field, meas, pole_m=0.0):
    """C 点检核：已知地面点 field (E, N, H)，实测棱镜 meas (x, y, z)，杆高 pole_m → 偏差 dict（mm）。"""
    e, n, h = locate(station, *meas)
    de, dn, dh = e - field[0], n - field[1], (h - pole_m) - field[2]
    return dict(de_mm=round(de * 1000, 1), dn_mm=round(dn * 1000, 1), dh_mm=round(dh * 1000, 1),
                horizontal_mm=round(math.hypot(de, dn) * 1000, 1))


# ---------------------------------------------------------------------------
# 设站状态机（挂在 ln160 节点里）
# ---------------------------------------------------------------------------
def _xyz3(cmd, keys=('east', 'north', 'height')):
    out = []
    for k in keys:
        v = cmd.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 1e6:
            raise ValueError('%s 必须是数' % {'east': '东坐标', 'north': '北坐标', 'height': '高程'}[k])
        out.append(float(v))
    return tuple(out)


def _pole(cmd):
    v = cmd.get('pole_m', 0.0)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0.0 <= v <= 5.0:
        raise ValueError('棱镜杆高必须是 0–5 m')
    return float(v)


class StationKeeper:
    """设站：指令（station_*）、测控制点（取一段有效读数平均）、作废规则、存盘、读数 → 场地点。
    clock：单调时钟（秒）；wall：墙上时钟（存盘、App 显示）。线程：只在 ln160 节点的 ROS 线程里用。"""

    def __init__(self, path='~/rtk/ln160_station.json', clock=time.monotonic, wall=time.time):
        self.path = os.path.expanduser(path) if path else None
        self.clock, self.wall = clock, wall
        self.station = None           # 当前设站（dict，见 _status_station），作废的也留着（valid False）
        self.points = {}              # 'A' / 'B' / 'C'：已知 field、杆高 pole_m、实测 meas、测的时刻
        self.capture = None           # 正在测的点：name、field、pole_m、开始时刻、读数列表
        self.check = None             # 最近一次 C 点检核
        self.result = None            # 最近一条设站指令的结果（App 显示）
        self.link_id = None           # 当前蓝牙连接的标识（ln160 节点每次连上换一个）
        self._load()

    # ---- 存盘 ----
    def _load(self):
        if not self.path:
            return
        try:
            with open(self.path, encoding='utf-8') as f:
                d = json.load(f)
        except (OSError, ValueError):
            return
        if not isinstance(d, dict):
            return
        st = d.get('station')
        if isinstance(st, dict) and all(isinstance(st.get(k), (int, float)) for k in ('e0', 'n0', 'h0', 'theta')):
            self.station = dict(st)
            # 节点重启 = 换了一条连接：按规则作废（存盘里的 link_id 是上一个进程的，不可能再对上）
            if self.station.get('valid') and 'reconnect' in rules.TS_STATION_INVALIDATE:
                self.station.update(valid=False, invalid_reason=INVALIDATE_TEXT['reconnect'])
        pts = d.get('points')
        if isinstance(pts, dict):
            self.points = {k: v for k, v in pts.items() if k in ('A', 'B', 'C') and isinstance(v, dict)}

    def _save(self):
        if not self.path:
            return
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(dict(station=self.station, points=self.points), f, ensure_ascii=False)
            os.replace(tmp, self.path)
        except OSError:
            pass

    # ---- 状态 ----
    @property
    def valid(self):
        return bool(self.station and self.station.get('valid'))

    def invalidate(self, why):
        if self.valid:
            self.station.update(valid=False, invalid_reason=INVALIDATE_TEXT.get(why, why),
                                invalid_at=round(self.wall(), 3))
            self._save()

    def _set(self, station, check=None):
        station = dict(station, valid=True, invalid_reason=None, clockwise=bool(rules.TS_HA_CLOCKWISE),
                       created=round(self.wall(), 3), link_id=self.link_id, check=check)
        self.station = station
        self.check = None
        self._save()

    def _reply(self, op, ok, message):
        self.result = dict(t=round(self.wall(), 3), op=op, ok=ok, message=message)
        return ok, message

    # ---- 指令 ----
    def command(self, cmd):
        """App 经车端转发来的设站指令（/ln160/command 的 op station_*）→ (是否接受, 说明)。"""
        op = cmd.get('op')
        try:
            if op == 'station_origin':
                if self.link_id is None:
                    raise ValueError('全站仪没连上')
                self._set(origin_station())
                return self._reply(op, True, '已设站：仪器即原点，水平角 0 方向当北')
            if op == 'station_point':
                name = cmd.get('name')
                if name not in ('A', 'B', 'C'):
                    raise ValueError('控制点只能是 A、B、C')
                if self.link_id is None:
                    raise ValueError('全站仪没连上')
                field, pole = _xyz3(cmd), _pole(cmd)
                self.capture = dict(name=name, field=field, pole_m=pole, started=self.clock(), samples=[])
                return self._reply(op, True, '正在测 %s 点（%.0f s，棱镜要锁定、别动）' % (name, rules.TS_STATION_CAPTURE_S))
            if op == 'station_solve':
                a, b = self.points.get('A'), self.points.get('B')
                if not (a and a.get('meas') and b and b.get('meas')):
                    raise ValueError('A、B 两点都要先测')
                if a.get('link_id') != self.link_id or b.get('link_id') != self.link_id:
                    raise ValueError('A、B 不是这次连接测的（中间断过线），请重测')
                station, check = resect_ab(a['field'], b['field'], a['meas'], b['meas'], a['pole_m'], b['pole_m'])
                self._set(station, check)
                return self._reply(op, True, 'A/B 设站完成：间距差 %.1f mm，高差 %.1f mm'
                                   % (check['ab_error_mm'], check['height_spread_mm']))
            if op == 'station_check':
                c = self.points.get('C')
                if not self.valid:
                    raise ValueError('还没设站')
                if not (c and c.get('meas')) or c.get('link_id') != self.link_id:
                    raise ValueError('先测 C 点')
                r = check_point(self.station, c['field'], c['meas'], c['pole_m'])
                r['ok'] = r['horizontal_mm'] <= rules.TS_STATION_CHECK_TOL_M * 1000
                self.check = r
                self.station['c_check'] = r
                self._save()
                text = 'C 点检核%s：水平差 %.1f mm（限 %.0f mm），高差 %.1f mm' % (
                    '通过' if r['ok'] else '不通过', r['horizontal_mm'], rules.TS_STATION_CHECK_TOL_M * 1000, r['dh_mm'])
                return self._reply(op, r['ok'], text)
            if op == 'station_clear':
                self.station, self.capture, self.check = None, None, None
                self._save()
                return self._reply(op, True, '已清除设站')
        except ValueError as exc:
            return self._reply(op, False, str(exc))
        return self._reply(op, False, '不认识的设站操作')

    # ---- 连接 ----
    def on_link(self, link_id):
        """ln160 节点连上仪器（link_id 每条连接不同）或断开（None）。"""
        if link_id == self.link_id:
            return
        if self.capture is not None:
            self._capture_failed('测点途中全站仪断开了')
        if link_id is not None and self.station and self.station.get('link_id') != link_id \
                and 'reconnect' in rules.TS_STATION_INVALIDATE:
            self.invalidate('reconnect')
        self.link_id = link_id

    # ---- 读数 ----
    def on_mfild(self, d, t, link_id=None):
        """一帧 MFILD（ln160.parse_mfild 的结果，t = 收到时刻，单调时钟）→ 场地点 dict 或 None。
        只有读数质量 valid / averaging 且设站有效才出点；失锁、倾斜、整平、仪器报错一个都不出，不沿用上一点。"""
        if link_id is not None:
            self.on_link(link_id)
        q = d.get('quality')
        if d.get('leveling') not in (None, 0) and 'leveling' in rules.TS_STATION_INVALIDATE:
            self.invalidate('leveling')
        if q == 'tilt' and 'tilt' in rules.TS_STATION_INVALIDATE:
            self.invalidate('tilt')
        good = q in GOOD_QUALITY
        xyz = instrument_xyz(d['distance_m'], d['v_turns'], d['h_turns']) if good else None
        self._capture_step(xyz, q, t)
        if not good or not self.valid:
            return None
        e, n, h = locate(self.station, *xyz)
        return dict(t=t, east=e, north=n, height=h, quality=q, method=self.station['method'],
                    created=self.station.get('created'))

    def tick(self):
        """定时调：测点开始后迟迟收不到读数（数据流停了）也要给个结果，不能一直「正在测」。"""
        cap = self.capture
        if cap is not None and self.clock() - cap['started'] > rules.TS_STATION_CAPTURE_S + 2.0:
            self._capture_failed('%.0f s 没收到够用的读数' % (rules.TS_STATION_CAPTURE_S + 2.0))

    def _capture_failed(self, why):
        name = self.capture['name']
        self.capture = None
        self._reply('station_point', False, '%s 点没测成：%s' % (name, why))

    def _capture_step(self, xyz, quality, t):
        cap = self.capture
        if cap is None:
            return
        if xyz is None:
            if quality not in ('waiting_distance',):
                return self._capture_failed('读数不可用（%s），棱镜要锁定、仪器别动' % quality)
            return
        cap['samples'].append(xyz)
        if t - cap['started'] < rules.TS_STATION_CAPTURE_S:
            return
        s = cap['samples']
        if len(s) < rules.TS_STATION_CAPTURE_MIN:
            return self._capture_failed('%.0f s 只有 %d 个有效读数（至少 %d 个）'
                                        % (rules.TS_STATION_CAPTURE_S, len(s), rules.TS_STATION_CAPTURE_MIN))
        spread = max(max(p[i] for p in s) - min(p[i] for p in s) for i in range(3))
        if spread > rules.TS_STATION_CAPTURE_SPREAD_M:
            return self._capture_failed('读数在跳（%.1f mm，限 %.0f mm），棱镜杆扶稳了再测'
                                        % (spread * 1000, rules.TS_STATION_CAPTURE_SPREAD_M * 1000))
        meas = tuple(sum(p[i] for p in s) / len(s) for i in range(3))
        name = cap['name']
        self.points[name] = dict(field=list(cap['field']), pole_m=cap['pole_m'], meas=[round(v, 5) for v in meas],
                                 samples=len(s), spread_mm=round(spread * 1000, 1), at=round(self.wall(), 3),
                                 link_id=self.link_id)
        self.capture = None
        self._save()
        self._reply('station_point', True, '%s 点测好了（%d 个读数，跳动 %.1f mm）' % (name, len(s), spread * 1000))

    def status(self):
        """给 /ln160/status 的 station 段（App 显示设站状态）。"""
        st = self.station
        out = dict(valid=self.valid, method=None, method_text=None, reason=None, created=None,
                   clockwise=bool(rules.TS_HA_CLOCKWISE), check=None, c_check=None,
                   capturing=self.capture['name'] if self.capture else None,
                   points={k: dict(field=v.get('field'), pole_m=v.get('pole_m'), measured=bool(v.get('meas')),
                                   this_link=v.get('link_id') == self.link_id and self.link_id is not None,
                                   spread_mm=v.get('spread_mm'))
                           for k, v in sorted(self.points.items())},
                   result=self.result)
        if st:
            out.update(method=st.get('method'), method_text=METHOD_TEXT.get(st.get('method')), created=st.get('created'),
                       e0=round(st['e0'], 4), n0=round(st['n0'], 4), h0=round(st['h0'], 4),
                       theta_deg=round(math.degrees(st['theta']) % 360.0, 5), check=st.get('check'),
                       c_check=st.get('c_check'), reason=None if st.get('valid') else st.get('invalid_reason'))
        else:
            out['reason'] = '还没设站'
        return out


# ---------------------------------------------------------------------------
# 开始作业前的检查（line_node 用；输入是 /gnss/status 的 total_station 段）
# ---------------------------------------------------------------------------
def start_block_reason(ts, status_age_s, max_age_s=None):
    """全站仪模式下能不能开始作业：能返回 None，不能返回给 App 看的原因（如实说明）。
    ts：total_station_node 发的 /gnss/status 里的 total_station 段；status_age_s：那条状态收到多久了（None = 没收到）。"""
    max_age_s = rules.TS_MAX_DATA_AGE_S if max_age_s is None else max_age_s
    if ts is None or status_age_s is None or status_age_s > max_age_s:
        return '全站仪定位节点没在发状态（超过 %.0f s），不能开始作业' % max_age_s
    if ts.get('input') == 'ln160':
        if not ts.get('connected'):
            return '全站仪没连上，不能开始作业'
        st = ts.get('station') or {}
        if not st.get('valid'):
            return '全站仪没设站（%s），不能开始作业' % (st.get('reason') or '还没设站')
        if not ts.get('locked'):
            return '全站仪没锁定棱镜（%s），不能开始作业' % (ts.get('lock_text') or '未锁定')
    age = ts.get('age_s')
    if age is None or age > max_age_s:
        return '全站仪定位数据超过 %.0f s 没更新，不能开始作业' % max_age_s
    return None
