"""LN-160 全站仪节点（组件 ln160）：车载 RK3588 自己的蓝牙经 SPP 连全站仪，App 经网页服务控制。

App ──WebSocket {"type":"ln160",...}──▶ 网页服务 ──/ln160/command──▶ 本节点 ──SPP──▶ LN-160
App ◀──遥测 ln160──────────────────── 网页服务 ◀──/ln160/status─── 本节点 ◀──SPP─── LN-160

话题
  /ln160/command  std_msgs/String JSON：
      {"op":"scan"}                                  搜索附近的 LN 仪器 12 s
      {"op":"connect","address":"BC:FF:AC:01:6A:B6","name":"LN-160_LV006774"}
                                                     连这台并记住（以后开机自动连）
      {"op":"disconnect"}                            先停转（SMOTR）再断开，不再自动连
      {"op":"repair"}                                删配对记录重新配对（配对坏了时）
      {"op":"send","cmd":"RTRCK","params":["0"],"id":"x"}   发一条 LN 指令（车端算校验和、排队）
      {"op":"jog","h":-10,"v":0}                     按住转动（RSSPD 档位），0.3 s 续一次，松开发 0,0（车端发 SMOTR）
      {"op":"track","id":"x"}                        开始跟踪：SFILD → SMOTR → RTRCK,0 → 重开数据流
      {"op":"refresh","id":"x"}                      刷新：ONUMB → MBATT → OSTNG
      {"op":"settings","settings":{...},"id":"x"}    保存参数：ISTNG → ITRGT → IATMS → OSTNG 回读
      {"op":"station","action":...,"id":"x"}         设站（见 ln160_station.StationManager.command）：
          origin 仪器即原点 / manual 手工设站 / known 填控制点 / clear_point / capture 采控制点 / cancel / apply 应用 A/B
  /ln160/status   std_msgs/String JSON，5 Hz：连接状态、仪器信息、电量、最新测量、指令结果、收发日志
  /ln160/raw      std_msgs/String，每帧 "收到时刻(秒),原文"（作业记录/排查用）
  /ln160/point    geometry_msgs/PointStamped，有斜距时棱镜在仪器坐标系（frame_id ln160）里的位置
  /ln160/site_point  std_msgs/String JSON，棱镜中心的场地坐标（东、北、高，按当前设站换算），只在读数有效
                  （valid / averaging）且坐标系有效时发：{"t":墙钟,"t_mono":本机单调时钟收到时刻,"east","north","z",
                  "quality","mode","generation"}。全站仪定位（user_rules.TS_INPUT = 'ln160'）的 total_station_node 订阅它，
                  仪器只有这一个蓝牙连接（2026-12-01）
记住的仪器和上次保存成功的参数存 ~/rtk/ln160.json（RK3588_LN160_STATE 可改）；
设站存同目录 ln160_station.json（RK3588_LN160_STATION 可改）。
App 上的基本操作照搬 LaserLevelControl 的全站仪控制弹窗，指令顺序见 ln160.py 开头。
"""
import errno
import json
import os
import queue
import select
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ln160  # noqa: E402
import ln160_link  # noqa: E402
import ln160_station  # noqa: E402

RELEASE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BACKOFF_S = (2.0, 3.0, 5.0, 10.0, 15.0, 30.0)
STATUS_PERIOD_S = 0.2
CLOSE_WAIT_S = 2.6           # 断开前等 SMOTR 应答最多这么久（同 LaserLevelControl）


def friendly_error(exc, channel=None):
    """连接失败的原因 → App 上看得懂的话。"""
    if isinstance(exc, OSError) and exc.errno is not None:
        e = exc.errno
        if e in (errno.EHOSTDOWN, errno.EHOSTUNREACH):
            return '全站仪没开机或不在蓝牙范围内'
        if e == errno.ECONNREFUSED:
            return '全站仪拒绝了串口连接（通道 %s）' % channel
        if e in (errno.EACCES, errno.EPERM):
            return '蓝牙认证失败，可点「重新配对」'
        if e in (errno.ETIMEDOUT,) or isinstance(exc, TimeoutError):
            return '连接超时'
        if e == errno.EBUSY:
            return '蓝牙忙，稍后自动重试'
        if e == errno.ECONNRESET:
            return '全站仪断开了连接'
    if isinstance(exc, TimeoutError):
        return '连接超时'
    return str(exc) or exc.__class__.__name__


class Ln160Worker:
    """蓝牙线程：管连接（配对、连、断线重连）、收发、点动看门狗，给 ROS 那边出状态快照和原始帧。"""

    def __init__(self, state_path='~/rtk/ln160.json', adapter='hci0', pin='0000', channel=None,
                 rate=0, average=0, bluez_factory=None, open_rfcomm=None, sdp_channel=None,
                 clock=time.monotonic, wall=time.time, station_path=None, station=None):
        self.state_path = os.path.expanduser(state_path)
        self.adapter, self.pin, self.fixed_channel = adapter, pin, channel
        self.rate, self.average = rate, average
        self.bluez_factory = bluez_factory or (lambda: ln160_link.Bluez(adapter, pin))
        self.open_rfcomm = open_rfcomm or self._open_rfcomm
        self.sdp_channel = sdp_channel or self._sdp_channel
        self.clock, self.wall = clock, wall
        self.commands = queue.Queue()
        self.frames = queue.Queue(maxsize=2000)
        self.lock = threading.Lock()
        self.snapshot = {'state': 'starting'}
        self.stop_event = threading.Event()
        self.thread = None
        self.bluez = None
        self.bluez_error = None
        self.sock = None
        self.out = bytearray()
        self.session = None
        self.state = 'off'
        self.error = None
        self.channel = None
        self.connected_at = None
        self.attempts = 0
        self.reconnects = 0
        self.next_try = 0.0
        self.devices = []
        self.devices_at = 0.0
        self.results = deque(maxlen=8)
        self.closing_until = None
        self.target, self.enabled, self.settings = self._load()
        # 设站（仪器读数 → 场地坐标）：只在蓝牙线程里用
        if station is None:
            import user_rules
            station = ln160_station.StationManager(
                station_path or os.path.join(os.path.dirname(self.state_path), 'ln160_station.json'),
                clockwise=user_rules.TS_LN160_HZ_CLOCKWISE, qualities=user_rules.TS_LN160_QUALITIES)
        self.station = station
        self.site_points = queue.Queue(maxsize=500)

    # ---- 记住的仪器 --------------------------------------------------------
    def _load(self):
        try:
            with open(self.state_path, encoding='utf-8') as f:
                d = json.load(f)
        except (OSError, ValueError):
            return None, False, None
        if not isinstance(d, dict):
            return None, False, None
        try:
            settings = ln160.validate_settings(d.get('settings'))
        except ValueError:
            settings = None
        try:
            t = d.get('target') or {}
            addr = ln160_link.normalize_address(t.get('address'))
            return {'address': addr, 'name': str(t.get('name') or '')[:64]}, bool(d.get('enabled')), settings
        except (ValueError, TypeError, AttributeError):
            return None, False, settings

    def _save(self):
        try:
            os.makedirs(os.path.dirname(self.state_path), exist_ok=True)
            tmp = self.state_path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                d = {'target': self.target, 'enabled': self.enabled}
                if self.settings is not None:
                    d['settings'] = self.settings
                json.dump(d, f, ensure_ascii=False)
            os.replace(tmp, self.state_path)
        except OSError:
            pass

    # ---- 线程 -------------------------------------------------------------
    def start(self):
        self.thread = threading.Thread(target=self.run, name='ln160-bt', daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=3.0)
        self._drop(None, reconnect=False)

    def command(self, msg):
        """ROS 回调线程调：放进队列，由蓝牙线程执行。"""
        self.commands.put(msg)

    def status(self):
        with self.lock:
            return dict(self.snapshot)

    def run(self):
        last_status = 0.0
        while not self.stop_event.is_set():
            self.step()
            now = self.clock()
            if now - last_status >= STATUS_PERIOD_S:
                last_status = now
                self._publish_snapshot()

    def step(self):
        """蓝牙线程的一拍（测试里直接调）。"""
        self._ensure_bluez()
        self.station.tick(self.clock())
        while True:
            try:
                msg = self.commands.get_nowait()
            except queue.Empty:
                break
            self._handle(msg)
        if self.bluez is not None:
            try:
                self.bluez.iterate()
                if self.bluez.scanning:
                    self.bluez.poll_scan()
                    if self.clock() - self.devices_at > 1.0:
                        self.devices_at = self.clock()
                        self.devices = self.bluez.instruments()
            except Exception as exc:  # noqa: BLE001 — bluetoothd 重启等，下拍重来
                self.bluez_error = str(exc)
        if self.sock is not None:
            self._io()
            if self.closing_until is not None and (
                    self.session is None or self.clock() >= self.closing_until
                    or (self.session.pending is None and not self.session.queue and not self.out)):
                self._drop(None, reconnect=False)
                self.state, self.error = 'off', None
        elif self.enabled and self.target and self.clock() >= self.next_try:
            self._connect()
        else:
            time.sleep(0.05)

    def _ensure_bluez(self):
        if self.bluez is not None:
            return
        try:
            self.bluez = self.bluez_factory()
            self.bluez_error = None
        except Exception as exc:  # noqa: BLE001
            if self.bluez_error is None:
                self.bluez_error = '车上蓝牙不可用：%s' % exc

    # ---- App 指令 ---------------------------------------------------------
    def _reject(self, msg, text):
        r = {'t': round(self.wall(), 3), 'cmd': str(msg.get('cmd') or msg.get('op')), 'ok': False,
             'message': text, 'origin': 'car'}
        if msg.get('id'):
            r['id'] = str(msg['id'])[:32]
        self.results.append(r)

    def _accept(self, msg, text):
        r = {'t': round(self.wall(), 3), 'cmd': str(msg.get('op')), 'ok': True, 'message': text, 'origin': 'car'}
        if msg.get('id'):
            r['id'] = str(msg['id'])[:32]
        self.results.append(r)

    def _station_event(self, kind):
        """操作员动作让坐标系作废（照搬 LaserLevelControl）：如实记一条结果给 App。"""
        if self.station.operator_event(kind):
            self.results.append({'t': round(self.wall(), 3), 'cmd': 'station', 'ok': False, 'origin': 'car',
                                 'message': '坐标系已作废：%s，需重新设站' % self.station.reason})

    def _live(self, msg):
        """连着且不在断开中时返回会话，否则记一条失败结果。"""
        if self.session is None or self.closing_until is not None:
            self._reject(msg, '全站仪没连上')
            return None
        return self.session

    def _settings_saved(self, values):
        self.settings = values
        self._save()

    def _handle(self, msg):
        op = msg.get('op')
        if op == 'scan':
            if self.bluez is None:
                return self._reject(msg, self.bluez_error or '车上蓝牙不可用')
            try:
                self.bluez.start_scan(12.0)
                self.devices = self.bluez.instruments()
                self.devices_at = self.clock()
            except Exception as exc:  # noqa: BLE001
                self._reject(msg, '搜索失败：%s' % exc)
        elif op == 'connect':
            try:
                addr = ln160_link.normalize_address(msg.get('address'))
            except ValueError as exc:
                return self._reject(msg, str(exc))
            name = str(msg.get('name') or '')[:64]
            if self.target is None or self.target['address'] != addr:
                self.station.invalidate('已更换全站仪，请重新设站')
                self._drop(None, reconnect=False)
                self.channel = None
            if self.bluez is not None and self.bluez.scanning:
                self.bluez.stop_scan()
            if not name:
                name = next((d['name'] for d in self.devices if d['address'] == addr), '')
            self.target = {'address': addr, 'name': name}
            if self.closing_until is not None and self.session is not None:
                self.closing_until = None            # 断开途中又点了连接同一台：接着用
                self.state = 'connected'
            self.enabled = True
            self.attempts = 0
            self.next_try = 0.0
            self.error = None
            self._save()
        elif op == 'disconnect':
            self.enabled = False
            self._save()
            if self.session is not None:
                self._station_event('disconnect')      # 操作员断开要先停转、停跟踪：同 LaserLevelControl 作废
            if self.session is not None and self.sock is not None:
                # 先停转（点动、跟踪都停），等 SMOTR 应答或 2.6 s 再关串口
                self.session.jog(0, 0)
                if self.session.pending is None or self.session.pending[0] != 'SMOTR':
                    self.session.send('SMOTR', origin='disconnect')
                self.closing_until = self.clock() + CLOSE_WAIT_S
                self.state, self.error = 'disconnecting', None
            else:
                self._drop(None, reconnect=False)
                self.state, self.error = 'off', None
        elif op == 'repair':
            if self.target is None:
                return self._reject(msg, '还没选全站仪')
            self._drop(None, reconnect=False)
            if self.bluez is not None:
                self.bluez.forget(self.target['address'])
            self.channel = None
            self.enabled, self.attempts, self.next_try, self.error = True, 0, 0.0, None
            self._save()
        elif op == 'send':
            session = self._live(msg)
            if session is None:
                return
            try:
                cmd, params = ln160.validate_send(msg.get('cmd'), msg.get('params'))
                session.send(cmd, params, origin='app', req_id=msg.get('id'))
            except ValueError as exc:
                return self._reject(msg, str(exc))
            if cmd in ('LSLON', 'LSLOF'):
                self._station_event('leveling')
            elif cmd == 'SMOTR':
                self._station_event('stop_tracking')
        elif op == 'jog':
            h, v = msg.get('h', 0), msg.get('v', 0)
            if not all(type(x) is int and -12 <= x <= 12 for x in (h, v)):
                return self._reject(msg, '转动档位必须是 -12–12 的整数')
            if (h, v) == (0, 0) and self.session is not None:
                return self.session.jog(0, 0)        # 松手：断开途中也照样停
            session = self._live(msg)
            if session is not None:
                session.jog(h, v)
        elif op in ('track', 'refresh'):
            session = self._live(msg)
            if session is not None:
                getattr(session, op)(req_id=str(msg['id'])[:32] if msg.get('id') else None)
        elif op == 'settings':
            session = self._live(msg)
            if session is None:
                return
            try:
                values = ln160.validate_settings(msg.get('settings'))
            except ValueError as exc:
                return self._reject(msg, str(exc))
            session.save_settings(values, req_id=str(msg['id'])[:32] if msg.get('id') else None)
            self._station_event('settings')
        elif op == 'station':
            ok, text = self.station.command(msg, self.clock(), self.wall(),
                                            connected=self.session is not None and self.closing_until is None)
            (self._accept if ok else self._reject)(msg, text)
        else:
            self._reject(msg, '不认识的全站仪操作')

    # ---- 连接 -------------------------------------------------------------
    def _open_rfcomm(self, address, channel):
        return ln160_link.open_rfcomm(address, channel, self.bluez.local_address())

    def _sdp_channel(self, address):
        return ln160_link.sdp_channel(address, self.bluez.adapter)

    def _connect(self):
        addr = self.target['address']
        try:
            if self.bluez is None:
                raise RuntimeError(self.bluez_error or '车上蓝牙不可用')
            dev = self.bluez.device(addr)
            if dev is None or not dev.get('Paired'):
                self._set_state('pairing')
                self.bluez.pair(addr)
            self._set_state('connecting')
            if self.channel is None:
                self.channel = self.fixed_channel or self.sdp_channel(addr) or ln160_link.DEFAULT_CHANNEL
            self.sock = self.open_rfcomm(addr, self.channel)
        except Exception as exc:  # noqa: BLE001
            self.sock = None
            self.error = friendly_error(exc, self.channel)
            if isinstance(exc, OSError) and exc.errno == errno.ECONNREFUSED and not self.fixed_channel:
                self.channel = None          # 下次重新查 SDP
            self.attempts += 1
            self.next_try = self.clock() + BACKOFF_S[min(self.attempts, len(BACKOFF_S)) - 1]
            self.state = 'waiting'
            return
        self.out.clear()
        self.session = ln160.Session(self._write, clock=self.clock, wall=self.wall,
                                     rate=self.rate, average=self.average,
                                     settings=self.settings, on_settings=self._settings_saved)
        self.session.start()
        self.state, self.error = 'connected', None
        self.connected_at = self.clock()
        self.station.connected(self.connected_at, self.wall())
        self.attempts = 0
        self._flush()

    def _set_state(self, state):
        self.state = state
        self._publish_snapshot()

    def _write(self, data):
        self.out.extend(data)

    def _flush(self):
        if not self.out or self.sock is None:
            return
        try:
            n = self.sock.send(bytes(self.out))
            del self.out[:n]
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as exc:
            self._drop(friendly_error(exc))

    def _io(self):
        sock = self.sock
        try:
            r, w, _ = select.select([sock], [sock] if self.out else [], [], 0.02)
        except (OSError, ValueError) as exc:
            return self._drop(friendly_error(exc))
        if w:
            self._flush()
        if r and self.sock is not None:
            try:
                data = sock.recv(4096)
            except (BlockingIOError, InterruptedError):
                data = None
            except OSError as exc:
                return self._drop(friendly_error(exc))
            if data == b'':
                return self._drop('全站仪断开了连接')
            if data:
                t = self.wall()
                t_mono = self.clock()
                for line, frame in self.session.feed(data):
                    try:
                        self.frames.put_nowait((t, line))
                    except queue.Full:
                        pass
                    if frame.cmd == 'MFILD' and frame.ack is None:
                        p = self.station.on_mfild(ln160.parse_mfild(frame.fields), t_mono, t)
                        if p is not None:
                            try:
                                self.site_points.put_nowait(p)
                            except queue.Full:
                                pass
        if self.session is not None and self.session.tick() == 'reconnect':
            return self._drop('开着数据流却 10 s 没收到数据，重连')
        self._flush()

    def _drop(self, reason, reconnect=True):
        if self.sock is not None:
            self.station.disconnected(self.clock())
        sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if self.session is not None:
            # 断开前的指令结果留着给 App 看
            self.results.extend(self.session.results)
        self.session = None
        self.out.clear()
        self.connected_at = None
        self.closing_until = None
        if reason is not None:
            self.error = reason
            self.reconnects += 1
        if reconnect and self.enabled:
            self.state = 'waiting'
            self.next_try = self.clock() + 1.0
        elif not self.enabled:
            self.state = 'off'

    # ---- 状态快照 ----------------------------------------------------------
    def _publish_snapshot(self):
        now = self.clock()
        snap = {
            't': round(self.wall(), 3),
            'state': self.state,
            'error': self.error, 'bluetooth': self.bluez is not None,
            'bluetooth_error': self.bluez_error,
            'target': self.target, 'enabled': self.enabled,
            'scanning': bool(self.bluez is not None and self.bluez.scanning),
            'devices': self.devices[:8], 'channel': self.channel,
            'connected_s': None if self.connected_at is None else round(now - self.connected_at, 1),
            'attempts': self.attempts, 'reconnects': self.reconnects,
            'retry_in_s': (round(max(0.0, self.next_try - now), 1)
                           if self.state == 'waiting' and self.enabled else None),
        }
        results = list(self.results)
        if self.session is not None:
            snap.update(self.session.status())
            results += snap.get('results') or []
        results.sort(key=lambda r: r.get('t') or 0)
        snap['results'] = results[-8:]
        snap['station'] = self.station.status(now)
        with self.lock:
            self.snapshot = snap

    @classmethod
    def from_env(cls, env=os.environ):
        def num(name, default, lo, hi):
            try:
                v = int(env.get(name, default))
            except ValueError:
                return default
            return v if lo <= v <= hi else default
        ch = env.get('RK3588_LN160_CHANNEL')
        station = env.get('RK3588_LN160_STATION')
        return cls(state_path=env.get('RK3588_LN160_STATE', '~/rtk/ln160.json'),
                   station_path=os.path.expanduser(station) if station else None,
                   adapter=env.get('RK3588_LN160_ADAPTER', 'ud100'),
                   pin=env.get('RK3588_LN160_PIN', '0000'),
                   channel=int(ch) if ch and ch.isdigit() and 1 <= int(ch) <= 30 else None,
                   rate=num('RK3588_LN160_RATE', 0, 0, 2), average=num('RK3588_LN160_AVERAGE', 0, 0, 4))


def attach(node, worker):
    """把 worker 接到 ROS：订阅指令、发状态 / 原始帧 / 棱镜点。"""
    from std_msgs.msg import String
    from geometry_msgs.msg import PointStamped

    pub_status = node.create_publisher(String, '/ln160/status', 5)
    pub_raw = node.create_publisher(String, '/ln160/raw', 50)
    pub_point = node.create_publisher(PointStamped, '/ln160/point', 50)   # 只出有效读数（同 App 判定）
    pub_site = node.create_publisher(String, '/ln160/site_point', 50)     # 场地坐标（设站后），给全站仪定位

    def on_command(msg):
        try:
            d = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(d, dict):
            worker.command(d)

    def publish_status():
        pub_status.publish(String(data=json.dumps(worker.status(), ensure_ascii=False,
                                                  separators=(',', ':'))))

    def drain():
        for _ in range(200):
            try:
                site = worker.site_points.get_nowait()
            except queue.Empty:
                break
            pub_site.publish(String(data=json.dumps(site, allow_nan=False, separators=(',', ':'))))
        for _ in range(200):
            try:
                t, line = worker.frames.get_nowait()
            except queue.Empty:
                break
            pub_raw.publish(String(data='%.3f,%s' % (t, ln160.printable(line))))
            f = ln160.parse_frame(line)
            if f is None or f.cmd != 'MFILD' or f.ack is not None:
                continue
            d = ln160.parse_mfild(f.fields)
            if not d or d['quality'] not in ln160.GOOD_QUALITY:
                continue                                 # 失锁、倾斜、整平、仪器报错时不出点
            x, y, z = ln160.polar_to_local(d['distance_m'], d['v_turns'], d['h_turns'])
            p = PointStamped()
            p.header.frame_id = 'ln160'
            p.header.stamp.sec = int(t)
            p.header.stamp.nanosec = int((t - int(t)) * 1e9)
            p.point.x, p.point.y, p.point.z = x, y, z
            pub_point.publish(p)

    node.create_subscription(String, '/ln160/command', on_command, 10)
    node.create_timer(STATUS_PERIOD_S, publish_status)
    node.create_timer(0.02, drain)


def main():
    import signal
    import rclpy
    from rclpy.node import Node
    sys.path.insert(0, RELEASE_ROOT)
    from robot_core.service_watchdog import watchdog

    # 只看 ROS 循环：蓝牙线程配对/连接会阻塞几十秒，不能因此被 systemd 重启
    watchdog.start('ros')
    rclpy.init()
    node = Node('ln160')
    worker = Ln160Worker.from_env()
    worker.start()
    attach(node, worker)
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
        worker.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
