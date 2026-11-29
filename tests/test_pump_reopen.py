"""手动关泵后自动作业不再开泵；手动重新打开随时生效（作业行驶中也一样），且仍守底盘安全联锁。"""
import ast
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'radar_system'), str(ROOT)]
from pump_control import PumpControl

SOURCE = (ROOT / 'radar_system/radar_web_server.py').read_text(encoding='utf-8')
TREE = ast.parse(SOURCE)


def compiled(nodes, name):
    return compile(ast.Module(body=nodes, type_ignores=[]), name, 'exec')


# 真实的 WebSocket 水泵分支与两个联锁函数，不导入 ROS、不启动硬件。
BRANCH = compiled(next(n for n in ast.walk(TREE) if isinstance(n, ast.If)
                       and ast.unparse(n.test) == "kind == 'pump'").body, 'pump-websocket')
BLOCKERS = compiled([n for n in TREE.body if isinstance(n, ast.FunctionDef)
                     and n.name in ('pump_safety_blocker', 'pump_blocker')], 'pump-blockers')


def blockers(mode='NAVIGATION', healthy=True, fresh=True, phase='RUNNING', painting=False, bridge=True):
    motion = NS(fresh=lambda: fresh, lock=threading.Lock(), state=dict(mode=mode, healthy=healthy))
    scope = dict(bridge_node=NS(motion=motion) if bridge else None, data_lock=threading.Lock(),
                 state=dict(line=dict(task='route', phase=phase),
                            paint=dict(painting=painting, _rx_monotonic=100.)),
                 time=NS(monotonic=lambda: 100.))
    exec(BLOCKERS, scope)
    return scope['pump_safety_blocker'], scope['pump_blocker']


class PumpReopen(unittest.TestCase):
    def pump(self, mode='simulation'):
        p = PumpControl(enabled=True)
        p.ready = True
        p.output_mode = mode
        sent = []
        p._send = lambda cmd: sent.append(cmd) or True
        return p, sent

    def dispatch(self, pump, enabled=True, action='mode', safety=None, blocker='paint_protected'):
        replies = []
        cmd = dict(type='pump', action=action, enabled=enabled, pressure=40, run='outputmode', id='m1')
        exec(BRANCH, dict(cmd=cmd, session='tablet', time=NS(monotonic=lambda: 100.),
                          snapshot_state=lambda: {}, configuration_allowed=lambda *a: False,
                          pump_safety_blocker=lambda: safety, pump_blocker=lambda: blocker,
                          pump_manual_blocker=lambda: blocker, PUMP=pump,
                          reply=lambda *args: replies.append(args)))
        return replies[0][1] if replies else None

    def test_reopen_during_running_job_between_lines_selects_real_without_opening(self):
        # 行驶中、两条线之间：喷线资格 paint_protected，旧版用 configuration_allowed 一律拒绝。
        pump, sent = self.pump()
        self.assertTrue(self.dispatch(pump))
        self.assertEqual(pump.output_mode, 'real')
        self.assertEqual(pump.target_pressure, 40)
        self.assertFalse(any(c.get('enabled') for c in sent))            # 切模式本身不开泵
        pump.automatic(False, 'paint_protected', job_active=True)
        self.assertFalse(any(c.get('enabled') for c in sent))
        pump.automatic(True, None, job_active=True)                       # 到了下一条线才按资格出水
        self.assertTrue(any(c.get('enabled') for c in sent))

    def test_manual_close_during_job_keeps_automatic_spray_off(self):
        for action in ('mode', 'set'):
            with self.subTest(action=action):
                pump, sent = self.pump('real')
                pump.automatic(True, None, job_active=True)
                self.assertTrue(pump.wanted)
                self.assertTrue(self.dispatch(pump, enabled=False, action=action))
                self.assertEqual(pump.output_mode, 'simulation')
                self.assertFalse(pump.wanted)
                sent.clear()
                pump.automatic(True, None, job_active=True)               # 下一条线也不再自动开
                self.assertFalse(any(c.get('enabled') for c in sent))

    def test_reopen_still_respects_safety_interlocks_and_estop_latch(self):
        for safety in ('estop', 'fault', 'chassis_stale'):
            with self.subTest(safety=safety):
                pump, sent = self.pump()
                self.assertFalse(self.dispatch(pump, safety=safety))
                self.assertEqual(pump.output_mode, 'simulation'); self.assertEqual(sent, [])
        pump, sent = self.pump(); pump.latched = True
        self.assertFalse(self.dispatch(pump))
        self.assertEqual(pump.output_mode, 'simulation'); self.assertEqual(sent, [])
        pump, _ = self.pump(); pump.ready = False
        self.assertFalse(self.dispatch(pump))
        self.assertEqual(pump.output_mode, 'simulation')

    def test_manual_open_still_refused_during_automatic_job(self):
        pump, sent = self.pump('real')
        self.assertFalse(self.dispatch(pump, action='set', blocker='automatic_job'))
        self.assertFalse(any(c.get('enabled') for c in sent))

    def test_safety_blocker_ignores_paint_eligibility_but_pump_blocker_keeps_it(self):
        safety, blocker = blockers()
        self.assertIsNone(safety())
        self.assertEqual(blocker(), 'paint_protected')
        safety, blocker = blockers(painting=True)
        self.assertIsNone(safety()); self.assertIsNone(blocker())
        for kwargs, code in ((dict(mode='ESTOP'), 'estop'), (dict(mode='FAULT'), 'fault'),
                             (dict(healthy=False), 'fault'), (dict(fresh=False), 'chassis_stale'),
                             (dict(mode='PUSH'), 'chassis_stale'), (dict(bridge=False), 'chassis_stale')):
            with self.subTest(**kwargs):
                safety, blocker = blockers(**kwargs)
                self.assertEqual(safety(), code); self.assertEqual(blocker(), code)
        safety, blocker = blockers(mode='IDLE', phase='IDLE')
        self.assertIsNone(safety()); self.assertIsNone(blocker())


if __name__ == '__main__':
    unittest.main()
