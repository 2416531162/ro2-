"""全站仪 LN-160：协议组帧/解析、一问一答排队、看门狗、点动自动停、蓝牙线程连接/重连、App 指令校验与遥测。

蓝牙用假的（socketpair 当 RFCOMM，假 BlueZ 记配对），不碰真硬件。
"""
import ast
import errno
import json
from pathlib import Path
import socket
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
import ln160  # noqa: E402
import ln160_node  # noqa: E402
import ln160_link  # noqa: E402
import app_link  # noqa: E402


def frame(body):
    """测试里按手册自己算校验和（不调被测的 build）。"""
    b = body.encode('ascii')
    return b + ('%02X' % (sum(b) & 0xFF)).encode() + b'\r'


ACK = '\x06'
NAK = '\x15'


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class Protocol(unittest.TestCase):
    def test_build_matches_manual_checksum(self):
        self.assertEqual(ln160.build('ONUMB'), frame('@ONUMB,'))
        self.assertEqual(ln160.build('MFILD', 0, 0), frame('@MFILD,0,0,'))
        self.assertEqual(ln160.build('RSSPD', '3', '-5'), frame('@RSSPD,3,-5,'))
        # 与 Android 演示 App（usbbt Ln160.command）同一算法：@MBATT, 的字节和
        self.assertEqual(ln160.build('MBATT'), b'@MBATT,' + ('%02X' % (sum(b'@MBATT,') & 0xFF)).encode() + b'\r')

    def test_build_rejects_bad_id_and_comma(self):
        for bad in ('mfild', 'MFIL', 'MFILD1', ''):
            with self.assertRaises(ValueError):
                ln160.build(bad)
        with self.assertRaises(ValueError):
            ln160.build('IWSET', 'a,b')

    def test_parse_frames(self):
        f = ln160.parse_frame(frame('@MFILD,,0.24333000,0.45670000,2,2,0,1,0,0,0,')[:-1])
        self.assertEqual((f.cmd, f.ack), ('MFILD', None))
        d = ln160.parse_mfild(f.fields)
        self.assertIsNone(d['distance_m'])
        self.assertAlmostEqual(d['v_turns'], 0.24333)
        self.assertEqual((d['layout'], d['tracking'], d['tilt'], d['v_status']), (2, 2, 1, 0))
        ack = ln160.parse_frame(frame('@MFILD,' + ACK + ',')[:-1])
        self.assertIs(ack.ack, True)
        nak = ln160.parse_frame(frame('@RTRCK,' + NAK + ',E297,')[:-1])
        self.assertIs(nak.ack, False)
        self.assertEqual(nak.error, 'E297')
        self.assertEqual(nak.text, '@RTRCK,<NAK>,E297,' + nak.text[-2:])
        # 手册示例里 ID 前多一个空格
        ok = ln160.parse_frame(frame('@ LGLOF,OK,')[:-1])
        self.assertEqual((ok.cmd, ok.fields), ('LGLOF', ['OK']))
        self.assertIsNone(ln160.parse_frame(b'@MFILD,1,2,00'))          # 校验和不对
        self.assertIsNone(ln160.parse_frame(b'garbage'))

    def test_mfild_errors_and_distance(self):
        d = ln160.parse_mfild(ln160.parse_frame(frame('@MFILD,E200,0.25000000,0.33300000,2,0,0,1,0,4,0,')[:-1]).fields)
        self.assertIsNone(d['distance_m'])
        self.assertEqual(d['errors'], ['E200'])
        d = ln160.parse_mfild(['12.3456', '0.25', '0.5', '0', '2', '0', '1', '0', '0', '0'])
        self.assertAlmostEqual(d['distance_m'], 12.3456)

    def test_polar_to_local(self):
        x, y, z = ln160.polar_to_local(10.0, 0.25, 0.0)       # 水平、水平角 0
        self.assertAlmostEqual(x, 10.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(z, 0.0)
        x, y, z = ln160.polar_to_local(10.0, 0.25, 0.25)      # 顺时针 90° → 右侧 = -y
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, -10.0)
        x, y, z = ln160.polar_to_local(2.0, 0.0, 0.3)         # 天顶
        self.assertAlmostEqual(z, 2.0)

    def test_splitter_handles_split_and_crlf(self):
        sp = ln160.Splitter()
        whole = frame('@MBATT,3,') + b'\n' + frame('@MBATT,4,')
        self.assertEqual(sp.feed(whole[:5]), [])
        lines = sp.feed(whole[5:])
        self.assertEqual([ln160.parse_frame(x).fields for x in lines], [['3'], ['4']])

    def test_validate_send(self):
        self.assertEqual(ln160.validate_send('rssPD', [3, -5]), ('RSSPD', ['3', '-5']))
        self.assertEqual(ln160.validate_send('IHANG', [0.25]), ('IHANG', ['0.25']))
        self.assertEqual(ln160.validate_send('MFILD', []), ('MFILD', []))
        self.assertEqual(ln160.validate_send('OWSET', ['1', '4']), ('OWSET', ['1', '4']))   # 表外只查格式
        for cmd, params in (('RSSPD', [13, 0]), ('RSSPD', [1]), ('RTRCK', [2]), ('LGLON', [0, 3]),
                            ('IATMS', [15, 300]), ('ABCDE', ['x,y']), ('RTRCK', [True]), ('RSSPD', ['a', '1']),
                            ('MFILD', [0, 0, 0])):
            with self.assertRaises(ValueError, msg=(cmd, params)):
                ln160.validate_send(cmd, params)


class FakeInstrument:
    """收车端发来的帧，按手册回 ACK / 数据。"""
    def __init__(self, session, clock):
        self.session, self.clock = session, clock
        self.sent = []
        self.ack = True

    def write(self, data):
        self.sent.append(ln160.parse_frame(data[:-1]))

    def reply(self, body):
        return self.session.feed(frame(body))

    def ack_last(self):
        f = self.sent[-1]
        if self.ack:
            self.reply('@%s,%s,' % (f.cmd, ACK))
        else:
            self.reply('@%s,%s,E297,' % (f.cmd, NAK))

    def mfild(self, n=1, dist='12.3456', tail='0,2,0,1,0,0,0'):
        for _ in range(n):
            self.reply('@MFILD,%s,0.25,0.125,%s,' % (dist, tail))

    def answer(self, data):
        """ACK 最后一条，再回它的数据（查询类：ACK 之后才有数据）。"""
        self.ack_last()
        self.reply('@%s,%s,' % (self.sent[-1].cmd, data))


def session(clock):
    holder = {}
    s = ln160.Session(lambda b: holder['inst'].write(b), clock=clock, wall=clock)
    inst = holder['inst'] = FakeInstrument(s, clock)
    return s, inst


class SessionLogic(unittest.TestCase):
    def test_start_is_one_question_at_a_time(self):
        clock = Clock()
        s, inst = session(clock)
        s.start()
        self.assertEqual([f.cmd for f in inst.sent], ['ONUMB'])          # 等 ACK 再发下一条
        inst.ack_last()
        inst.reply('@ONUMB,LN-160,LV006774,1-1.00,9-1.00,3-1.00,4-1.00,5-1.00,0040,')
        self.assertEqual([f.cmd for f in inst.sent], ['ONUMB', 'MBATT'])
        inst.ack_last()
        self.assertEqual(inst.sent[-1].cmd, 'MBATT')                     # ACK 之后等电量数据
        inst.reply('@MBATT,4,')
        self.assertEqual(inst.sent[-1].cmd, 'OSTNG')
        inst.answer('1,3')
        self.assertEqual(inst.sent[-1].cmd, 'MFILD')
        self.assertEqual(inst.sent[-1].fields, ['0', '0'])
        inst.ack_last()
        for _ in range(20):
            clock.t += 0.05
            inst.mfild()
        st = s.status()
        self.assertEqual((st['model'], st['serial'], st['battery']), ('LN-160', 'LV006774', 4))
        self.assertEqual((st['settings']['buzzer'], st['settings']['power_off'], st['settings']['read']), (1, 3, True))
        self.assertEqual(st['settings']['diameter'], 34)                 # 读不回来的用默认 / 上次保存的
        self.assertEqual(st['mfild']['quality'], 'valid')
        self.assertAlmostEqual(st['mfild']['height_m'], 0.0)
        self.assertTrue(st['stream'])
        self.assertAlmostEqual(st['hz'], 20.0, delta=0.5)
        self.assertAlmostEqual(st['mfild']['h_deg'], 45.0)
        self.assertEqual(st['mfild']['local'][2], 0.0)
        self.assertEqual(st['mfild']['tracking'], 2)

    def test_stop_jumps_queue_and_timeout_frees_it(self):
        clock = Clock()
        s, inst = session(clock)
        s.send('RTRCK', ['0'])
        s.send('LGLON', ['0', '2'])
        s.send('SMOTR', [])
        self.assertEqual([f.cmd for f in inst.sent], ['RTRCK'])
        clock.t += 3.0                                    # RTRCK 没应答
        s.tick()
        self.assertEqual([f.cmd for f in inst.sent], ['RTRCK', 'SMOTR'])
        self.assertEqual(s.results[-1]['cmd'], 'RTRCK')
        self.assertFalse(s.results[-1]['ok'])
        inst.ack_last()
        self.assertEqual(inst.sent[-1].cmd, 'LGLON')
        inst.ack_last()
        inst.reply('@LGLON,OK,')
        self.assertTrue(s.status()['lights']['guide'])

    def test_nak_reports_error_text_with_request_id(self):
        clock = Clock()
        s, inst = session(clock)
        inst.ack = False
        s.send('RTRCK', ['0'], req_id='abc')
        inst.ack_last()
        r = s.results[-1]
        self.assertEqual((r['id'], r['ok']), ('abc', False))
        self.assertIn('仪器忙', r['message'])

    def test_stream_watchdog_restarts_then_asks_reconnect(self):
        clock = Clock()
        s, inst = session(clock)
        s.send('MFILD', ['0', '0'], origin='auto')
        inst.ack_last()
        inst.mfild(3)
        clock.t += 2.5
        self.assertIsNone(s.tick())
        self.assertEqual(inst.sent[-1].cmd, 'MFILD')       # 同一连接里重发
        self.assertEqual(s.restarts, 1)
        inst.ack_last()
        clock.t += 1.0
        s.tick()
        self.assertEqual(len(inst.sent), 2)                 # 2 s 内不重复重发
        clock.t += 7.0
        self.assertIsNone(s.tick())                         # 距最后收到（重发的 ACK）8 s
        clock.t += 2.5
        self.assertEqual(s.tick(), 'reconnect')

    def test_stopped_stream_has_no_watchdog(self):
        clock = Clock()
        s, inst = session(clock)
        s.send('SFILD', [])
        inst.ack_last()
        clock.t += 60.0
        self.assertIsNone(s.tick())
        self.assertEqual(len(inst.sent), 1)

    def test_jog_sends_on_change_and_stops_without_renewal(self):
        clock = Clock()
        s, inst = session(clock)
        s.jog(-5, 0)
        self.assertEqual((inst.sent[-1].cmd, inst.sent[-1].fields), ('RSSPD', ['0', '-5']))   # 竖直在前
        inst.ack_last()
        for _ in range(3):
            clock.t += 0.3
            s.jog(-5, 0)
            s.tick()
        self.assertEqual(len(inst.sent), 1)                 # 同档位只续时间
        clock.t += 1.2
        s.tick()
        self.assertEqual(inst.sent[-1].cmd, 'SMOTR')                    # 停转用 SMOTR（同 LaserLevelControl）
        self.assertEqual(s.status()['jog'], [0, 0])

    def test_jog_release_sends_stop_once(self):
        clock = Clock()
        s, inst = session(clock)
        s.jog(0, 3)
        inst.ack_last()
        s.jog(0, 0)
        self.assertEqual(inst.sent[-1].cmd, 'SMOTR')
        inst.ack_last()
        s.jog(0, 0)
        self.assertEqual(len(inst.sent), 2)

    def test_jog_stops_after_10_s_until_released(self):
        clock = Clock()
        s, inst = session(clock)
        s.jog(10, 0)
        inst.ack_last()
        for _ in range(34):                                 # 按住 10.2 s，每 0.3 s 续一次
            clock.t += 0.3
            s.jog(10, 0)
            s.tick()
        self.assertEqual([f.cmd for f in inst.sent], ['RSSPD', 'SMOTR'])
        self.assertTrue(s.status()['jog_blocked'])
        inst.ack_last()
        clock.t += 0.3
        s.jog(10, 0)                                        # 还按着：不再转
        self.assertEqual(len(inst.sent), 2)
        s.jog(0, 0)                                         # 松手
        s.jog(-10, 0)                                       # 再按：可以转
        self.assertEqual((inst.sent[-1].cmd, inst.sent[-1].fields), ('RSSPD', ['0', '-10']))

    def test_stop_drops_queued_jog(self):
        clock = Clock()
        s, inst = session(clock)
        s.send('MBATT', [])
        s.jog(10, 0)                                        # 排在 MBATT 后面
        s.jog(0, 0)                                         # 还没发就松手
        inst.answer('4')
        self.assertEqual([f.cmd for f in inst.sent], ['MBATT', 'SMOTR'])

    def test_track_sequence_like_laserlevel(self):
        clock = Clock()
        s, inst = session(clock)
        s.track(req_id='t1')
        for _ in range(4):
            inst.ack_last()
        self.assertEqual([(f.cmd, f.fields) for f in inst.sent],
                         [('SFILD', []), ('SMOTR', []), ('RTRCK', ['0']), ('MFILD', ['0', '0'])])
        r = [x for x in s.results if x.get('id') == 't1']
        self.assertEqual((r[0]['cmd'], r[0]['ok']), ('RTRCK', True))
        self.assertTrue(s.stream_wanted)

    def test_refresh_reads_info_and_settings(self):
        clock = Clock()
        s, inst = session(clock)
        s.stream_wanted = True
        s.refresh(req_id='r1')
        inst.answer('LN-160,LV1,1-1.00')
        inst.answer('5')
        inst.answer('0,2')
        self.assertEqual([f.cmd for f in inst.sent], ['ONUMB', 'MBATT', 'OSTNG'])   # 开着流不重开
        st = s.status()
        self.assertEqual((st['serial'], st['battery'], st['settings']['power_off']), ('LV1', 5, 2))
        self.assertTrue(any(x.get('id') == 'r1' and x['ok'] for x in s.results))

    def test_query_without_data_times_out_then_continues(self):
        clock = Clock()
        s, inst = session(clock)
        s.send('ONUMB', [])
        s.send('RTRCK', ['0'])
        inst.ack_last()
        self.assertEqual(len(inst.sent), 1)                 # 等 ONUMB 数据
        clock.t += 3.1
        s.tick()
        self.assertEqual(inst.sent[-1].cmd, 'RTRCK')

    def test_save_settings_writes_then_reads_back(self):
        clock = Clock()
        saved = []
        holder = {}
        s = ln160.Session(lambda b: holder['inst'].write(b), clock=clock, wall=clock, on_settings=saved.append)
        inst = holder['inst'] = FakeInstrument(s, clock)
        values = ln160.validate_settings({'buzzer': 0, 'power_off': 2, 'prism_type': 0, 'diameter': 62,
                                          'constant': -17.54, 'temperature': 28, 'pressure': 1002})
        self.assertEqual(values['constant'], -17.5)
        s.save_settings(values, req_id='p1')
        inst.ack_last()
        inst.ack_last()
        inst.ack_last()
        inst.answer('0,2')
        self.assertEqual([(f.cmd, f.fields) for f in inst.sent],
                         [('ISTNG', ['0', '2']), ('ITRGT', ['0', '62', '-17.5']), ('IATMS', ['28', '1002']),
                          ('OSTNG', [])])
        st = s.status()
        self.assertEqual(st['settings_save']['state'], 'ok')
        self.assertEqual((st['settings']['diameter'], st['settings']['constant']), (62, -17.5))
        self.assertEqual(saved, [values])
        self.assertTrue(any(x.get('id') == 'p1' and x['ok'] for x in s.results))

    def test_save_settings_readback_mismatch_and_nak(self):
        clock = Clock()
        s, inst = session(clock)
        values = dict(ln160.SETTINGS_DEFAULT)
        s.save_settings(values)
        for _ in range(3):
            inst.ack_last()
        inst.answer('1,0')                                  # 自动关机没改过去
        self.assertEqual(s.status()['settings_save']['state'], 'failed')
        self.assertIn('回读不一致', s.status()['settings_save']['message'])
        self.assertEqual(s.status()['settings']['diameter'], 34)
        # 第一条就被拒：后面的不发
        s.save_settings(values)
        inst.ack = False
        inst.ack_last()
        self.assertEqual(s.status()['settings_save']['state'], 'failed')
        self.assertEqual(inst.sent[-1].cmd, 'ISTNG')
        self.assertFalse(s.queue)
        with self.assertRaises(ValueError):
            ln160.validate_settings(dict(values, diameter=0))
        with self.assertRaises(ValueError):
            ln160.validate_settings(dict(values, constant=float('nan')))

    def test_busy_stream_retries_and_requeries_info(self):
        clock = Clock()
        s, inst = session(clock)
        s.start()
        inst.ack = False                                    # 开机整平中：都回忙
        inst.ack_last()                                     # ONUMB 忙
        inst.ack_last()                                     # MBATT 忙
        inst.ack_last()                                     # OSTNG 忙
        inst.ack_last()                                     # MFILD 忙
        self.assertTrue(s.stream_wanted)                    # 忙不算关流
        inst.ack = True
        clock.t += 2.5
        s.tick()
        self.assertEqual(inst.sent[-1].cmd, 'MFILD')        # 看门狗重开
        inst.ack_last()
        inst.mfild(tail='0,0,0,1,1,0,0')                    # 还在整平：不补查
        self.assertEqual(inst.sent[-1].cmd, 'MFILD')
        inst.mfild(tail='0,0,0,1,0,0,0')                    # 整平完：补查一次
        self.assertEqual(inst.sent[-1].cmd, 'ONUMB')

    def test_quality_and_last_valid_hold(self):
        def q(fields):
            return ln160.parse_mfild(fields.split(','))['quality']
        self.assertEqual(q('12.3,0.25,0.125,0,2,0,1,0,0,0'), 'valid')
        self.assertEqual(q('12.3,0.25,0.125,0,2,0,1,0,1,0'), 'averaging')
        self.assertEqual(q(',0.25,0.125,0,0,0,1,0,0,0'), 'no_distance')
        self.assertEqual(q('E297,0.25,0.125,0,2,0,1,0,0,0'), 'waiting_distance')
        self.assertEqual(q('E200,0.25,0.125,0,2,0,1,0,0,0'), 'error')
        self.assertEqual(q('0.5,0.25,0.125,0,2,0,1,0,0,0'), 'out_of_range')
        self.assertEqual(q('12.3,0.25,0.125,0,3,0,1,0,0,0'), 'tracking_lost')
        self.assertEqual(q('12.3,0.25,0.125,0,0,1,1,0,0,0'), 'rotating')
        self.assertEqual(q('12.3,0.25,0.125,0,2,0,2,0,0,0'), 'tilt')
        self.assertEqual(q('12.3,0.25,0.125,0,2,0,1,1,0,0'), 'leveling')
        self.assertEqual(q('12.3,0.25,0.125,0,2,0,1,0,0,1'), 'angle_range')
        clock = Clock()
        s, inst = session(clock)
        inst.mfild(dist='10.0')
        clock.t += 1.0
        inst.mfild(dist='E297')                              # 斜距暂时没刷新：留着上一有效读数
        st = s.status()
        self.assertEqual(st['mfild']['quality'], 'waiting_distance')
        self.assertEqual((st['last_valid']['distance_m'], st['last_valid']['age_s']), (10.0, 1.0))
        clock.t += 4.5
        self.assertIsNone(s.status()['last_valid'])          # 超过 5 s 不再给
        inst.mfild(dist='10.0')
        inst.mfild(dist='12.0', tail='0,3,0,1,0,0,0')        # 失锁：立刻撤掉
        self.assertIsNone(s.status()['last_valid'])

    def test_bad_checksum_counted_not_crashing(self):
        clock = Clock()
        s, _ = session(clock)
        s.feed(b'@MFILD,1,2,3,ZZ\r')
        self.assertEqual(s.bad_frames, 1)


class UsbAdapterTest(unittest.TestCase):
    def test_ud100_can_be_hci1_and_ambiguous_ids_require_explicit_selection(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'bluetooth'
            root.mkdir()
            def add(name, vendor, product):
                usb = Path(tmp) / ('usb-' + name)
                hci = usb / 'interface' / 'bluetooth' / name
                hci.mkdir(parents=True)
                (usb / 'idVendor').write_text(vendor)
                (usb / 'idProduct').write_text(product)
                (root / name).symlink_to(hci)
            add('hci0', '1234', '5678')
            with self.assertRaisesRegex(ValueError, '未找到'):
                ln160_link.ud100_adapter(root)
            add('hci1', '0a12', '0001')
            self.assertEqual(ln160_link.ud100_adapter(root), 'hci1')
            add('hci2', '0a12', '0001')
            with self.assertRaisesRegex(ValueError, '多个'):
                ln160_link.ud100_adapter(root)

    def test_sdp_and_rfcomm_use_selected_controller(self):
        peer, local = 'BC:FF:AC:01:6A:B6', '00:11:22:33:44:55'
        with mock.patch.object(ln160_link.shutil, 'which', return_value='sdptool'), \
                mock.patch.object(ln160_link.subprocess, 'run', return_value=NS(stdout='Channel: 3')) as run:
            self.assertEqual(ln160_link.sdp_channel(peer, 'hci1'), 3)
            self.assertEqual(run.call_args.args[0], ['sdptool', '-i', 'hci1', 'search', '--bdaddr', peer, 'SP'])
        with mock.patch.object(ln160_link, 'socket') as api:
            sock = ln160_link.open_rfcomm(peer, 3, local)
            sock.assert_has_calls([mock.call.bind((local, 0)), mock.call.connect((peer, 3))])


class FakeBluez:
    def __init__(self, paired=False):
        self.paired = paired
        self.pair_calls = []
        self.forgotten = []
        self.scanning = False

    def iterate(self):
        pass

    def poll_scan(self):
        pass

    def device(self, address):
        return {'Paired': self.paired}

    def pair(self, address):
        self.pair_calls.append(address)
        self.paired = True

    def start_scan(self, seconds):
        self.scanning = True

    def stop_scan(self):
        self.scanning = False

    def instruments(self):
        return [{'address': 'BC:FF:AC:01:6A:B6', 'name': 'LN-160_LV006774', 'paired': self.paired, 'rssi': -53}]

    def forget(self, address):
        self.forgotten.append(address)
        self.paired = False


class WorkerLink(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = str(Path(self.tmp.name) / 'ln160.json')
        self.bluez = FakeBluez()
        self.opened = []
        self.peers = []
        self.fail = None

        def open_rfcomm(addr, ch):
            self.opened.append((addr, ch))
            if self.fail:
                raise self.fail
            car, inst = socket.socketpair()
            car.setblocking(False)
            self.peers.append(inst)
            return car

        self.clock = Clock()
        self.worker = ln160_node.Ln160Worker(state_path=self.path, bluez_factory=lambda: self.bluez,
                                             open_rfcomm=open_rfcomm, sdp_channel=lambda a: 1,
                                             clock=self.clock, wall=self.clock)

    def tearDown(self):
        self.worker.stop()
        for p in self.peers:
            p.close()
        self.tmp.cleanup()

    def read_peer(self):
        inst = self.peers[-1]
        inst.settimeout(1.0)
        data = inst.recv(4096)
        return [ln160.parse_frame(x) for x in ln160.Splitter().feed(data)]

    def test_idle_without_target_never_touches_bluetooth(self):
        for _ in range(3):
            self.worker.step()
        self.assertEqual(self.opened, [])
        self.assertEqual(self.bluez.pair_calls, [])

    def test_connect_pairs_streams_and_remembers(self):
        self.worker.command({'op': 'scan'})
        self.worker.step()
        self.worker.command({'op': 'connect', 'address': 'bc:ff:ac:01:6a:b6'})
        self.worker.step()          # 处理指令
        self.worker.step()          # 连接
        self.assertEqual(self.bluez.pair_calls, ['BC:FF:AC:01:6A:B6'])
        self.assertEqual(self.opened, [('BC:FF:AC:01:6A:B6', 1)])
        self.assertEqual(self.worker.state, 'connected')
        self.assertEqual(self.worker.target['name'], 'LN-160_LV006774')    # 名字从扫描结果补上
        self.assertEqual([f.cmd for f in self.read_peer()], ['ONUMB'])
        inst = self.peers[-1]
        inst.sendall(frame('@ONUMB,' + ACK + ',') + frame('@ONUMB,LN-160,LV006774,1-1.00,'))
        for _ in range(3):
            self.worker.step()
        self.assertEqual([f.cmd for f in self.read_peer()], ['MBATT'])
        saved = json.loads(Path(self.path).read_text(encoding='utf-8'))
        self.assertEqual(saved, {'target': {'address': 'BC:FF:AC:01:6A:B6', 'name': 'LN-160_LV006774'},
                                 'enabled': True})
        # 重启后自动连同一台
        again = ln160_node.Ln160Worker(state_path=self.path, bluez_factory=lambda: self.bluez)
        self.assertEqual((again.target['address'], again.enabled), ('BC:FF:AC:01:6A:B6', True))

    def test_app_send_reaches_instrument_and_peer_close_reconnects(self):
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6', 'name': 'LN-160'})
        self.worker.step()
        self.worker.step()
        inst = self.peers[-1]
        for cmd, data in (('ONUMB', 'LN-160,LV1,1-1.00'), ('MBATT', '4'), ('OSTNG', '1,4'), ('MFILD', None)):
            self.assertEqual([f.cmd for f in self.read_peer()], [cmd])
            inst.sendall(frame('@%s,%s,' % (cmd, ACK)) + (frame('@%s,%s,' % (cmd, data)) if data else b''))
            for _ in range(2):
                self.worker.step()
        self.worker.command({'op': 'send', 'cmd': 'RTRCK', 'params': ['0'], 'id': 'q1'})
        self.worker.step()
        self.worker.step()
        self.assertEqual([(f.cmd, f.fields) for f in self.read_peer()], [('RTRCK', ['0'])])
        inst.close()
        for _ in range(3):
            self.worker.step()
        self.assertEqual(self.worker.state, 'waiting')
        self.assertEqual(self.worker.error, '全站仪断开了连接')
        self.clock.t += 1.5
        self.worker.step()
        self.assertEqual(len(self.opened), 2)                   # 自动重连
        self.assertEqual(self.bluez.pair_calls, ['BC:FF:AC:01:6A:B6'])   # 已配对不再配

    def test_host_down_backs_off_with_friendly_error(self):
        self.fail = OSError(errno.EHOSTDOWN, 'Host is down')
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6'})
        self.worker.step()
        self.worker.step()
        self.assertEqual(self.worker.error, '全站仪没开机或不在蓝牙范围内')
        self.worker.step()
        self.assertEqual(len(self.opened), 1)                   # 2 s 内不再试
        self.clock.t += 2.1
        self.worker.step()
        self.assertEqual(len(self.opened), 2)
        self.worker._publish_snapshot()
        self.assertEqual(self.worker.status()['state'], 'waiting')

    def test_disconnect_stops_retrying_and_send_rejected(self):
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6'})
        self.worker.step()
        self.worker.step()
        self.worker.command({'op': 'disconnect'})
        self.worker.command({'op': 'send', 'cmd': 'SMOTR', 'id': 'z'})
        self.worker.step()
        self.clock.t += 60
        self.worker.step()
        self.assertEqual(len(self.opened), 1)
        self.worker._publish_snapshot()
        st = self.worker.status()
        self.assertEqual(st['state'], 'off')
        z = [r for r in st['results'] if r.get('id') == 'z']
        self.assertEqual([r['ok'] for r in z], [False])            # 断开途中的指令被拒
        self.assertFalse(json.loads(Path(self.path).read_text(encoding='utf-8'))['enabled'])

    def connected_peer(self):
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6', 'name': 'LN-160'})
        self.worker.step()
        self.worker.step()
        inst = self.peers[-1]
        for cmd, data in (('ONUMB', 'LN-160,LV1,1-1.00'), ('MBATT', '4'), ('OSTNG', '1,4'), ('MFILD', None)):
            self.assertEqual([f.cmd for f in self.read_peer()], [cmd])
            inst.sendall(frame('@%s,%s,' % (cmd, ACK)) + (frame('@%s,%s,' % (cmd, data)) if data else b''))
            for _ in range(2):
                self.worker.step()
        return inst

    def test_disconnect_stops_motor_first(self):
        inst = self.connected_peer()
        self.worker.command({'op': 'disconnect'})
        self.worker.step()
        self.assertEqual(self.worker.state, 'disconnecting')
        self.assertEqual([f.cmd for f in self.read_peer()], ['SMOTR'])
        self.worker.command({'op': 'track', 'id': 'late'})          # 断开途中不再接指令
        self.worker.step()
        self.assertEqual(self.worker.results[-1]['id'], 'late')
        inst.sendall(frame('@SMOTR,' + ACK + ','))
        for _ in range(2):
            self.worker.step()
        self.assertEqual((self.worker.state, self.worker.sock), ('off', None))

    def test_disconnect_closes_after_wait_without_reply(self):
        self.connected_peer()
        self.worker.command({'op': 'disconnect'})
        self.worker.step()
        self.clock.t += 2.7
        self.worker.step()
        self.assertEqual((self.worker.state, self.worker.sock), ('off', None))

    def test_track_and_settings_ops_and_saved_settings_survive_restart(self):
        inst = self.connected_peer()
        self.worker.command({'op': 'track', 'id': 'k1'})
        self.worker.step()
        self.assertEqual([f.cmd for f in self.read_peer()], ['SFILD'])
        for cmd in ('SFILD', 'SMOTR', 'RTRCK', 'MFILD'):
            inst.sendall(frame('@%s,%s,' % (cmd, ACK)))
            for _ in range(2):
                self.worker.step()
        values = {'buzzer': 1, 'power_off': 5, 'prism_type': 1, 'diameter': 34, 'constant': -7.0,
                  'temperature': 20, 'pressure': 990}
        self.worker.command({'op': 'settings', 'settings': values, 'id': 'p'})
        self.worker.step()
        for cmd in ('ISTNG', 'ITRGT', 'IATMS'):
            inst.sendall(frame('@%s,%s,' % (cmd, ACK)))
            for _ in range(2):
                self.worker.step()
        inst.sendall(frame('@OSTNG,' + ACK + ',') + frame('@OSTNG,1,5,'))
        for _ in range(2):
            self.worker.step()
        self.worker._publish_snapshot()
        st = self.worker.status()
        self.assertEqual(st['settings_save']['state'], 'ok')
        self.assertEqual(st['settings']['temperature'], 20)
        saved = json.loads(Path(self.path).read_text(encoding='utf-8'))
        self.assertEqual(saved['settings'], values)
        again = ln160_node.Ln160Worker(state_path=self.path, bluez_factory=lambda: self.bluez)
        self.assertEqual(again.settings['pressure'], 990)
        self.worker.command({'op': 'settings', 'settings': dict(values, pressure=99)})
        self.worker.step()
        self.assertFalse(self.worker.results[-1]['ok'])

    def test_repair_forgets_and_pairs_again(self):
        self.bluez.paired = True
        self.worker.command({'op': 'connect', 'address': 'BC:FF:AC:01:6A:B6'})
        self.worker.step()
        self.worker.step()
        self.assertEqual(self.bluez.pair_calls, [])
        self.worker.command({'op': 'repair'})
        self.worker.step()
        self.worker.step()
        self.assertEqual(self.bluez.forgotten, ['BC:FF:AC:01:6A:B6'])
        self.assertEqual(self.bluez.pair_calls, ['BC:FF:AC:01:6A:B6'])

    def test_no_bluetooth_reports_instead_of_crashing(self):
        def broken():
            raise RuntimeError('no dbus')
        w = ln160_node.Ln160Worker(state_path=self.path, bluez_factory=broken)
        w.command({'op': 'scan'})
        w.step()
        w._publish_snapshot()
        st = w.status()
        self.assertFalse(st['bluetooth'])
        self.assertIn('no dbus', st['bluetooth_error'])
        self.assertFalse(st['results'][-1]['ok'])

    def test_bad_jog_rejected(self):
        self.worker.command({'op': 'jog', 'h': 20, 'v': 0})
        self.worker.step()
        self.assertFalse(self.worker.results[-1]['ok'])


class AppLink(unittest.TestCase):
    def test_parse_command(self):
        cmd = app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'send', 'cmd': 'rssPD', 'params': [0, 3],
                                                 'id': 'a1'}))
        self.assertEqual(cmd, {'type': 'ln160', 'id': 'a1', 'op': 'send', 'cmd': 'RSSPD', 'params': ['0', '3']})
        cmd = app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'connect', 'address': 'bc-ff-ac-01-6a-b6'}))
        self.assertEqual(cmd['address'], 'BC:FF:AC:01:6A:B6')
        self.assertEqual(app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'jog', 'h': -4}))['v'], 0)
        cmd = app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'settings', 'id': 's1', 'settings': {
            'buzzer': 1, 'power_off': 4, 'prism_type': 1, 'diameter': 34, 'constant': -7, 'temperature': 15,
            'pressure': 1013}}))
        self.assertEqual(cmd['settings']['constant'], -7.0)
        self.assertEqual(app_link.parse_command(json.dumps({'type': 'ln160', 'op': 'track', 'id': 't'}))['op'], 'track')
        for bad in ({'op': 'fly'}, {'op': 'send', 'cmd': 'RTRCK', 'params': [5]}, {'op': 'connect', 'address': 'x'},
                    {'op': 'jog', 'h': 1.5}, {'op': 'jog', 'v': 99},
                    {'op': 'settings', 'settings': {'power_off': 9}}, {'op': 'settings'}):
            with self.assertRaises(app_link.CommandError, msg=bad):
                app_link.parse_command(json.dumps(dict(bad, type='ln160')))

    def test_telemetry(self):
        self.assertIsNone(app_link.ln160_telemetry(None, 10.0))
        self.assertEqual(app_link.ln160_telemetry({'state': 'connected', '_rx_monotonic': 1.0}, 10.0),
                         {'state': 'node_down'})
        status = {'state': 'connected', 'hz': 20.0, '_rx_monotonic': 9.5, 'firmware': ['x'] * 8,
                  'mfild': {'distance_m': 5.0, 'h_deg': 10.0, 'v_turns': 0.25, 'errors': []},
                  'log': [{'t': i, 'dir': 'rx', 'text': str(i)} for i in range(40)],
                  'results': [{'t': i, 'cmd': 'MBATT', 'ok': True} for i in range(9)]}
        tel = app_link.ln160_telemetry(status, 10.0)
        self.assertEqual(tel['state'], 'connected')
        self.assertEqual(tel['firmware'], 'x')               # 只带第一个模块的固件版本
        self.assertNotIn('v_turns', tel['mfild'])
        self.assertEqual(len(tel['log']), 12)
        self.assertEqual(tel['log'][-1]['text'], '39')
        self.assertEqual(len(tel['results']), 6)
        json.dumps(tel, allow_nan=False)

    def test_build_telemetry_carries_ln160_only_when_present(self):
        self.assertNotIn('ln160', app_link.build_telemetry({}, now=10.0, seq=1))
        tel = app_link.build_telemetry({'ln160': {'state': 'off', '_rx_monotonic': 9.9}}, now=10.0, seq=1)
        self.assertEqual(tel['ln160']['state'], 'off')


class WebForward(unittest.TestCase):
    """网页服务里 kind == 'ln160' 那一支：只转发到 /ln160/command，jog 不回 ack（每 0.3 s 一条）。"""
    SOURCE = (ROOT / 'radar_system/radar_web_server.py').read_text(encoding='utf-8')
    BRANCH = compile(ast.Module(body=next(n for n in ast.walk(ast.parse(SOURCE)) if isinstance(n, ast.If)
                                          and ast.unparse(n.test) == "kind == 'ln160'").body, type_ignores=[]),
                     'ln160-branch', 'exec')

    def run_branch(self, cmd, bridge=True):
        published, replies = [], []
        node = NS(pub_ln160=NS(publish=published.append)) if bridge else None
        scope = dict(cmd=cmd, bridge_node=node, json=json, String=lambda data: NS(data=data),
                     reply=lambda c, ok, msg: replies.append((ok, msg)))
        exec(self.BRANCH, scope)
        return [json.loads(m.data) for m in published], replies

    def test_forward(self):
        pub, rep = self.run_branch({'type': 'ln160', 'op': 'send', 'cmd': 'SMOTR', 'params': [], 'id': 'k'})
        self.assertEqual(pub, [{'op': 'send', 'cmd': 'SMOTR', 'params': [], 'id': 'k'}])
        self.assertEqual(rep, [(True, 'forwarded')])
        pub, rep = self.run_branch({'type': 'ln160', 'op': 'jog', 'h': 2, 'v': 0})
        self.assertEqual((len(pub), rep), (1, []))
        pub, rep = self.run_branch({'type': 'ln160', 'op': 'scan'}, bridge=False)
        self.assertEqual((pub, rep[0][0]), ([], False))


if __name__ == '__main__':
    unittest.main()
