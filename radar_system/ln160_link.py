"""车载 RK3588 自己的蓝牙（BlueZ）连 LN-160：扫描、配对、经典蓝牙 SPP（RFCOMM）连接。

- 配对：LN-160 不认证就不让开 RFCOMM（11-30 在平板上实测，对端 ~2 s 后以 Authentication Failure 断开）。
  这里用 D-Bus 调 Device1.Pair，并注册只属于本进程的代理（NoInputNoOutput = Just Works，旧式 PIN 配对答 PIN），
  不抢默认代理，不影响平板 RTK 蓝牙中继和第三方 BLE 服务。配好后设 Trusted，链路密钥由 bluetoothd 存盘。
- 连接：普通 RFCOMM socket，安全级别 MEDIUM（先认证 + 加密再开 RFCOMM，和 Windows 一样）。
  SPP 通道先用 sdptool 查，查不到用 1（11-30 实测 LN-160 是 1）。
- 扫描：只在 App 点「搜索」时做 12 s 经典蓝牙扫描，不常驻扫描（和车载 WiFi 热点同一颗芯片，少占空口）。
所有 D-Bus 调用都在 ln160_node 的蓝牙线程里做。
"""
from pathlib import Path
import re
import shutil
import socket
import struct
import subprocess
import time

SOL_BLUETOOTH = 274
BT_SECURITY = 4
BT_SECURITY_MEDIUM = 2
ADDR_RE = re.compile(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}')
AGENT_PATH = '/com/bantu/ln160/agent'
DEFAULT_CHANNEL = 1


def normalize_address(address):
    a = str(address or '').strip().upper().replace('-', ':')
    if not ADDR_RE.fullmatch(a):
        raise ValueError('蓝牙地址格式不对')
    return a


def looks_like_ln(name):
    """仪器名像 LN-160_LV006774 / LN-100 / LN-150。"""
    return bool(name) and str(name).upper().startswith('LN-')


def ud100_adapter(root=Path('/sys/class/bluetooth')):
    """Resolve the USB controller each time it is opened; hci numbers can change after replug."""
    matches = []
    for entry in root.glob('hci*'):
        if not re.fullmatch(r'hci[0-9]+', entry.name):
            continue
        for parent in entry.resolve().parents:
            try:
                usb_id = ((parent / 'idVendor').read_text().strip().lower(),
                          (parent / 'idProduct').read_text().strip().lower())
            except OSError:
                continue
            if usb_id == ('0a12', '0001'):
                matches.append(entry.name)
            break
    if not matches:
        raise ValueError('未找到 UD100（USB 0a12:0001），请检查 RK3588 的 USB 连接')
    if len(matches) > 1:
        raise ValueError('有多个相同 USB 蓝牙适配器，请用 RK3588_LN160_ADAPTER 指定 hci 编号')
    return matches[0]


def sdp_channel(address, adapter, timeout=8.0):
    """sdptool 查对方 SPP 的 RFCOMM 通道；查不到返回 None。"""
    tool = shutil.which('sdptool')
    if not tool:
        return None
    try:
        out = subprocess.run([tool, '-i', adapter, 'search', '--bdaddr', address, 'SP'], capture_output=True,
                             text=True, timeout=timeout).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r'Channel:\s*(\d+)', out)
    return int(m.group(1)) if m else None


def open_rfcomm(address, channel, local_address, timeout=12.0):
    """连对方 RFCOMM 通道，返回非阻塞 socket。认证/加密由内核按安全级别先做完。"""
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    try:
        sock.setsockopt(SOL_BLUETOOTH, BT_SECURITY, struct.pack('BB', BT_SECURITY_MEDIUM, 0))
        sock.settimeout(timeout)
        sock.bind((normalize_address(local_address), 0))
        sock.connect((address, int(channel)))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise


class Bluez:
    """BlueZ D-Bus：扫描、查设备、配对。没有 python3-dbus / gi 或没有蓝牙适配器时构造就抛错。"""

    def __init__(self, adapter='hci0', pin='0000'):
        if adapter != 'ud100' and not re.fullmatch(r'hci[0-9]+', adapter):
            raise ValueError('蓝牙适配器名无效')
        import dbus
        import dbus.service
        from dbus.mainloop.glib import DBusGMainLoop
        from gi.repository import GLib
        DBusGMainLoop(set_as_default=True)
        self.dbus = dbus
        self.context = GLib.MainContext.default()
        self.bus = dbus.SystemBus()
        self.selector = adapter
        self.pin = pin
        self.scan_until = None
        self.agent = None
        self._agent_registered = False
        self._service = dbus.service

    # ---- 基础 -------------------------------------------------------------
    def iterate(self, limit=64):
        for _ in range(limit):
            if not self.context.pending():
                break
            self.context.iteration(False)

    def _iface(self, path, name):
        return self.dbus.Interface(self.bus.get_object('org.bluez', path), name)

    def _objects(self):
        return self._iface('/', 'org.freedesktop.DBus.ObjectManager').GetManagedObjects(timeout=2.0)

    @property
    def adapter(self):
        return ud100_adapter() if self.selector == 'ud100' else self.selector

    @property
    def adapter_path(self):
        return '/org/bluez/' + self.adapter

    def local_address(self):
        props = self._iface(self.adapter_path, 'org.freedesktop.DBus.Properties')
        return normalize_address(props.Get('org.bluez.Adapter1', 'Address', timeout=2.0))

    def device_path(self, address):
        return self.adapter_path + '/dev_' + address.replace(':', '_')

    def device(self, address):
        """BlueZ 里这台设备的属性 dict；BlueZ 还不认识它（没扫到过、没配对过）返回 None。"""
        props = self._objects().get(self.dbus.ObjectPath(self.device_path(address)), {})
        dev = props.get('org.bluez.Device1')
        return None if dev is None else {str(k): v for k, v in dev.items()}

    def adapter_ready(self):
        try:
            props = self._iface(self.adapter_path, 'org.freedesktop.DBus.Properties')
            return bool(props.Get('org.bluez.Adapter1', 'Powered', timeout=2.0))
        except self.dbus.exceptions.DBusException:
            return False

    # ---- 扫描 -------------------------------------------------------------
    def start_scan(self, seconds=12.0):
        adapter = self._iface(self.adapter_path, 'org.bluez.Adapter1')
        try:
            adapter.SetDiscoveryFilter({'Transport': 'bredr'}, timeout=2.0)
        except self.dbus.exceptions.DBusException:
            pass
        try:
            adapter.StartDiscovery(timeout=3.0)
        except self.dbus.exceptions.DBusException as exc:
            if 'InProgress' not in (exc.get_dbus_name() or ''):
                raise
        self.scan_until = time.monotonic() + seconds

    @property
    def scanning(self):
        return self.scan_until is not None

    def poll_scan(self):
        if self.scan_until is not None and time.monotonic() >= self.scan_until:
            self.stop_scan()

    def stop_scan(self):
        if self.scan_until is None:
            return
        self.scan_until = None
        try:
            self._iface(self.adapter_path, 'org.bluez.Adapter1').StopDiscovery(timeout=2.0)
        except self.dbus.exceptions.DBusException:
            pass

    def instruments(self):
        """BlueZ 里认识的 LN 系列仪器（扫到的 + 配对过的），信号强的在前。"""
        out = []
        prefix = self.adapter_path + '/dev_'
        for path, ifaces in self._objects().items():
            dev = ifaces.get('org.bluez.Device1')
            if not dev or not str(path).startswith(prefix):
                continue
            name = str(dev.get('Name') or dev.get('Alias') or '')
            if not looks_like_ln(name):
                continue
            rssi = dev.get('RSSI')
            out.append({'address': str(dev.get('Address')), 'name': name,
                        'paired': bool(dev.get('Paired')), 'rssi': None if rssi is None else int(rssi)})
        out.sort(key=lambda d: (d['rssi'] is None, -(d['rssi'] or 0)))
        return out

    def wait_known(self, address, timeout=15.0):
        """BlueZ 还不认识这台（没扫到过）时扫一会儿，直到出现；返回是否找到。"""
        if self.device(address) is not None:
            return True
        self.start_scan(timeout)
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                self.iterate()
                if self.device(address) is not None:
                    return True
                time.sleep(0.3)
            return False
        finally:
            self.stop_scan()

    # ---- 配对 -------------------------------------------------------------
    def _ensure_agent(self):
        if self._agent_registered:
            return
        service, dbus, owner = self._service, self.dbus, self

        class Agent(service.Object):
            @service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Release(self):
                owner._agent_registered = False

            @service.method('org.bluez.Agent1', in_signature='o', out_signature='s')
            def RequestPinCode(self, device):
                return owner.pin

            @service.method('org.bluez.Agent1', in_signature='o', out_signature='u')
            def RequestPasskey(self, device):
                return dbus.UInt32(int(owner.pin) if owner.pin.isdigit() else 0)

            @service.method('org.bluez.Agent1', in_signature='ouq', out_signature='')
            def DisplayPasskey(self, device, passkey, entered):
                pass

            @service.method('org.bluez.Agent1', in_signature='os', out_signature='')
            def DisplayPinCode(self, device, pincode):
                pass

            @service.method('org.bluez.Agent1', in_signature='ou', out_signature='')
            def RequestConfirmation(self, device, passkey):
                pass

            @service.method('org.bluez.Agent1', in_signature='o', out_signature='')
            def RequestAuthorization(self, device):
                pass

            @service.method('org.bluez.Agent1', in_signature='os', out_signature='')
            def AuthorizeService(self, device, uuid):
                pass

            @service.method('org.bluez.Agent1', in_signature='', out_signature='')
            def Cancel(self):
                pass

        if self.agent is None:
            self.agent = Agent(self.bus, AGENT_PATH)
        manager = self._iface('/org/bluez', 'org.bluez.AgentManager1')
        try:
            manager.RegisterAgent(AGENT_PATH, 'NoInputNoOutput', timeout=3.0)
        except dbus.exceptions.DBusException as exc:
            if 'AlreadyExists' not in (exc.get_dbus_name() or ''):
                raise
        self._agent_registered = True

    def pair(self, address, timeout=40.0):
        """没配对就配对（必要时先扫到它），然后设 Trusted。失败抛 RuntimeError（中文原因）。"""
        dev = self.device(address)
        if dev is None and not self.wait_known(address):
            raise RuntimeError('搜不到这台全站仪（没开机、离太远，或正连着别的控制器）')
        dev = self.device(address) or {}
        path = self.device_path(address)
        if not dev.get('Paired'):
            self._ensure_agent()
            done = {}
            self._iface(path, 'org.bluez.Device1').Pair(
                reply_handler=lambda: done.setdefault('ok', True),
                error_handler=lambda e: done.setdefault('error', e), timeout=timeout)
            deadline = time.monotonic() + timeout + 2.0
            while not done and time.monotonic() < deadline:
                self.iterate()
                time.sleep(0.05)
            err = done.get('error')
            if err is not None:
                name = err.get_dbus_name() if hasattr(err, 'get_dbus_name') else ''
                if 'AlreadyExists' not in (name or ''):
                    raise RuntimeError('配对失败：%s' % (getattr(err, 'get_dbus_message', lambda: str(err))() or name))
            elif not done:
                raise RuntimeError('配对超时')
        try:
            self._iface(path, 'org.freedesktop.DBus.Properties').Set(
                'org.bluez.Device1', 'Trusted', self.dbus.Boolean(True), timeout=2.0)
        except self.dbus.exceptions.DBusException:
            pass

    def forget(self, address):
        """删掉配对记录（换仪器 / 配对坏了时用）。"""
        try:
            self._iface(self.adapter_path, 'org.bluez.Adapter1').RemoveDevice(
                self.dbus.ObjectPath(self.device_path(address)), timeout=3.0)
        except self.dbus.exceptions.DBusException:
            pass

    def disconnect(self, address):
        try:
            self._iface(self.device_path(address), 'org.bluez.Device1').Disconnect(timeout=3.0)
        except self.dbus.exceptions.DBusException:
            pass
