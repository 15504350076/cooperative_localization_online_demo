#!/usr/bin/env python3
"""运行203新入口的真实子进程及打包；模拟ROS数据，验证通信设置和空话题拒绝。"""

import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile


def main():
    script = Path(__file__).resolve().with_name('record_box_203_20261127.py')
    with tempfile.TemporaryDirectory() as temporary:
        root = Path(temporary)
        # 仅模拟外部驱动发现；/proc读取仍走真实进程环境，不连接设备。
        pgrep = root / 'pgrep'
        pgrep.write_text(f'#!{sys.executable}\nimport os\nprint(os.getppid())\n')
        pgrep.chmod(0o755)
        fake = root / 'ros2'
        fake.write_text(f'#!{sys.executable}\n' + '''
import json, os, pathlib, signal, sqlite3, sys, time
args=sys.argv[1:]; i=args.index('-o'); bag=pathlib.Path(args[i+1]); topics=args[i+2:]
bag.mkdir()
with sqlite3.connect(bag/'data.db3') as db:
    db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT)')
    db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER)')
    for n,topic in enumerate(topics,1):
        db.execute('INSERT INTO topics VALUES(?,?)',(n,topic))
        if topic != os.environ.get('EMPTY_TOPIC'):
            db.execute('INSERT INTO messages VALUES(?,?)',(n,n))
(bag/'environment.json').write_text(json.dumps({k:os.environ[k] for k in
    ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION')}))
signal.signal(signal.SIGINT, lambda *args: sys.exit(0))
try:
    while True: time.sleep(.01)
finally:
    (bag/'metadata.yaml').write_text('fake metadata for process test')
''')
        fake.chmod(0o755)
        environment = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'],
                           ROS_DOMAIN_ID='99', ROS_LOCALHOST_ONLY='1',
                           RMW_IMPLEMENTATION='inherited_wrong_rmw')
        for run_id, empty in (('full', ''), ('empty_lidar', '/livox/lidar')):
            result = subprocess.run(
                [sys.executable, str(script), '-b', '203', '-d', '.5', '-r', run_id, '-o', str(root)],
                env=dict(environment, EMPTY_TOPIC=empty), text=True, capture_output=True, timeout=15)
            assert result.returncode == (1 if empty else 0), result.stdout + result.stderr
            bag_root = root / f'uwb_imu_livox_v203_{run_id}'
            config = json.loads((bag_root/'录制内容.json').read_text())
            assert config['topics'] == {
                'uwb': ['/uwb/range'], 'imu': ['/imu/raw'],
                'livox': ['/livox/lidar', '/livox/imu']}
            for name in config['topics']:
                actual = json.loads((bag_root/name/'environment.json').read_text())
                assert actual == {'ROS_DOMAIN_ID': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                                  'ROS_LOCALHOST_ONLY': '1' if name == 'imu' else '0'}
                assert (bag_root/name/'metadata.yaml').exists(), name
            archive = bag_root.with_suffix('.tar.gz')
            assert archive.exists() == (not empty)
            if empty:
                assert '未生成压缩包' in result.stdout
                assert (bag_root/'livox/data.db3').exists()
            else:
                with tarfile.open(archive) as tar:
                    assert len([n for n in tar.getnames() if n.endswith('/metadata.yaml')]) == 3
        # 当前专用入口不默默接收其他盒号，或无效的录制时长。
        for args in (['-b', '201'], ['-d', 'nan'], ['-d', '0']):
            result = subprocess.run([sys.executable, str(script), *args],
                                    env=environment, capture_output=True, text=True, timeout=5)
            assert result.returncode == 2, result.stdout + result.stderr
    print('PASS：203入口三路实际子进程停止保存、通信范围、四类消息、空话题拒绝与打包；未连接实盒。')


if __name__ == '__main__':
    main()
