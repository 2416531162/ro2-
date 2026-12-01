#!/usr/bin/env python3
"""不部署、不动车上服务，直接在车上试连 LN-160（和 ln160 节点同一套代码，只是不起 ROS）。

    python3 ln160_probe.py --scan                    # 扫 12 s，列出附近的 LN 仪器
    python3 ln160_probe.py BC:FF:AC:01:6A:B6         # 配对（需要时）、连接、开数据流，打印 30 s 状态
    python3 ln160_probe.py BC:FF:AC:01:6A:B6 --seconds 60 --send MBATT --send ONUMB

只发只读指令（ONUMB / MBATT / MFILD 开流，加上 --send 指定的）；不改记住的仪器（状态文件放临时目录）。
ln160 节点在跑时别同时用（两边会抢同一台仪器）。
"""
import argparse
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import ln160_link  # noqa: E402
import ln160_node  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('address', nargs='?')
    p.add_argument('--scan', action='store_true')
    p.add_argument('--seconds', type=float, default=30.0)
    p.add_argument('--send', action='append', default=[], help='额外发的 LN 指令，如 MBATT 或 MFILD,1,2')
    a = p.parse_args()
    with tempfile.TemporaryDirectory(prefix='ln160-probe-') as tmp:
        w = ln160_node.Ln160Worker(state_path=os.path.join(tmp, 'ln160.json'))
        if a.scan or not a.address:
            w.command({'op': 'scan'})
            end = time.monotonic() + 13
            while time.monotonic() < end:
                w.step()
            w._publish_snapshot()
            st = w.status()
            if not st['bluetooth']:
                print('车上蓝牙不可用：', st['bluetooth_error'])
            for d in st['devices']:
                print('%s  %-24s rssi %s  %s' % (d['address'], d['name'], d['rssi'], '已配对' if d['paired'] else ''))
            if not st['devices']:
                print('没扫到 LN 仪器')
            if not a.address:
                return
        w.command({'op': 'connect', 'address': ln160_link.normalize_address(a.address)})
        end = time.monotonic() + a.seconds
        last = 0.0
        sent = False
        while time.monotonic() < end:
            w.step()
            now = time.monotonic()
            if w.session is not None and not sent and now - (w.connected_at or now) > 2.0:
                sent = True
                for text in a.send:
                    parts = text.split(',')
                    w.command({'op': 'send', 'cmd': parts[0], 'params': parts[1:], 'id': text})
            if now - last >= 1.0:
                last = now
                w._publish_snapshot()
                st = w.status()
                m = st.get('mfild') or {}
                print('%-10s %-28s hz=%-5s 电量=%s 斜距=%s 水平=%s 竖直=%s 追踪=%s 错误=%s' % (
                    st['state'], (st.get('error') or '')[:28], st.get('hz'), st.get('battery'),
                    m.get('distance_m'), m.get('h_deg'), m.get('v_deg'), m.get('tracking'), m.get('errors')),
                    flush=True)
        w._publish_snapshot()
        st = w.status()
        print('型号', st.get('model'), '序列号', st.get('serial'), '通道', st.get('channel'),
              '收', st.get('rx_bytes'), 'B 发', st.get('tx_bytes'), 'B 坏帧', st.get('bad_frames'))
        for r in st.get('results') or []:
            print('结果', r)
        for line in (st.get('log') or [])[-20:]:
            print(line['dir'], line['text'], line.get('note') or '')
        w.stop()


if __name__ == '__main__':
    main()
