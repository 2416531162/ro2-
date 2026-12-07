"""车辆定位模式。作业节点写入选择，接收和融合进程按同一份配置重新初始化。"""
from dataclasses import dataclass, replace
import json
import os
from pathlib import Path
import re
import sys
import tempfile

STATION_NO_IMU = 'total_station_no_imu'
STATION_MODES = ('total_station', STATION_NO_IMU)
MODES = ('gnss', *STATION_MODES)


class ModeChanged(Exception):
    """让节点先关闭串口、ROS 和看门狗，再以新的模式启动。"""


def legacy_mode(default, rollback=Path('/opt/rk3588/rollback.json')):
    # 第一次从单模式升级时，原来的路线、保留任务属于旧包的定位坐标系。
    try:
        previous = Path(json.loads(rollback.read_text())['previous'])
        rules = (previous / 'radar_system/user_rules.py').read_text()
    except (OSError, ValueError, TypeError, KeyError):
        return default
    match = re.search(r"""^POSITION_SOURCE\s*=\s*['"](gnss|total_station)['"]""", rules, re.M)
    return match.group(1) if match else default


@dataclass(frozen=True)
class Selection:
    source: str
    legacy: str
    path: Path

    @classmethod
    def load(cls, path, default='gnss', rollback=Path('/opt/rk3588/rollback.json')):
        path = Path(path)
        try:
            data = json.loads(path.read_text())
        except FileNotFoundError:
            initial = legacy_mode(default, rollback)
            cls(initial, initial, path)._write(first=True)
            data = json.loads(path.read_text())
        if not isinstance(data, dict) or any(data.get(k) not in MODES for k in ('source', 'legacy')):
            raise ValueError('车辆定位模式配置无效')
        source = data['source']
        if source == 'total_station' and data.get('station_without_imu') is True:
            source = STATION_NO_IMU
        return cls(source, data['legacy'], path)

    def _write(self, first=False):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode='w', dir=self.path.parent, delete=False) as f:
            tmp = Path(f.name)
            try:
                state = {'source': self.source, 'legacy': self.legacy}
                if self.source == STATION_NO_IMU:
                    # 老版本回滚时仍能读取设站坐标系和保留的路线。
                    state.update(source='total_station', station_without_imu=True)
                json.dump(state, f)
                f.flush()
                os.fsync(f.fileno())
                if first:
                    try:
                        os.link(tmp, self.path)
                    except FileExistsError:
                        pass
                else:
                    os.replace(tmp, self.path)
            finally:
                tmp.unlink(missing_ok=True)

    def select(self, source):
        if source not in MODES:
            raise ValueError('未知的定位模式')
        if source != self.source:
            replace(self, source=source)._write()
            return True
        return False

    def check(self):
        if Selection.load(self.path).source != self.source:
            raise ModeChanged()

    @property
    def mission_dir(self):
        source = 'total_station' if self.source in STATION_MODES else self.source
        if source == self.legacy:
            return self.path.parent
        return self.path.parent / source


def current():
    import user_rules
    return Selection.load(Path.home() / 'rtk' / 'position_mode.json', user_rules.POSITION_SOURCE)


def run(main):
    try:
        main()
    except ModeChanged:
        os.execv(sys.executable, [sys.executable, '-u', *sys.argv])
