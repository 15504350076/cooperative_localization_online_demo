"""UWB/GNSS专用通信环境；没有本盒配置时保持原FastDDS默认。"""
import json
import os
from pathlib import Path
import subprocess

CONFIG = Path(__file__).with_name('uwb_transport.json')
PROC = Path('/proc')
KEYS = ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION',
        'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI')


def uwb_env(running=False):
    env = os.environ.copy()
    for key in KEYS:
        env.pop(key, None)
    env.update(ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    if running:
        pid = subprocess.run(['pgrep', '-n', '-f', '/gnss_uwb( |$)'],
                             text=True, capture_output=True).stdout.strip()
        if pid:
            values = dict(x.split('=', 1) for x in (PROC / pid / 'environ').read_text().split('\0') if '=' in x)
            env.update({key: values[key] for key in KEYS if key in values})
            return env
    if CONFIG.exists():
        values = json.loads(CONFIG.read_text())
        if not isinstance(values, dict) or any(key not in KEYS or not isinstance(value, str)
                                               for key, value in values.items()):
            raise ValueError('本盒uwb_transport.json应只包含ROS通信环境的字符串值')
        env.update(values)
    return env


if __name__ == '__main__':
    os.execvpe('ros2', ['ros2', 'launch', 'gnss_uwb', 'gnss_uwb_launch.py'], uwb_env())
