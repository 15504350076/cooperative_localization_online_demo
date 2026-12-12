#!/usr/bin/env python3
"""精简录包的命令、真实子进程到时保存、空话题报错及原程序选择检查；无需ROS或盒子。"""

from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
from unittest.mock import patch

import record_three_boxes_select_20261107 as select


def main():
    tools = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as temporary:
        root = Path(temporary)
        # 模拟ros2仅用于验证进程/文件控制；不代表实盒采集或ROS通信测试。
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
    (bag/'metadata.yaml').write_text('fake metadata for control test')
''')
        fake.chmod(0o755)
        environment = dict(os.environ, PATH=str(root) + os.pathsep + os.environ['PATH'],
                           RMW_IMPLEMENTATION='wrong_inherited_rmw', ROS_DOMAIN_ID='99')
        for mode, poses, empty in [('imu', False, ''), ('uwb-imu', True, ''),
                                    ('uwb-imu', False, '/imu/raw')]:
            run_id = mode + ('_poses' if poses else '_empty' if empty else '_plain')
            arguments = [sys.executable, str(tools / 'record_box_light_20261107.py'),
                         '-b', '201', '-m', mode, '-d', '.4', '-r', run_id, '-o', str(root)]
            if poses:
                arguments.append('-p')
            result = subprocess.run(arguments, env=dict(environment, EMPTY_TOPIC=empty),
                                    capture_output=True, text=True, timeout=15)
            assert result.returncode == (1 if empty else 0), result.stdout + result.stderr
            bag_root = root / f"{mode.replace('-', '_')}_v201_{run_id}"
            assert not (bag_root / 'livox').exists()
            assert (bag_root / 'uwb').exists() == (mode == 'uwb-imu')
            config = json.loads((bag_root / '录制内容.json').read_text())
            assert config['topics']['imu'] == ['/imu/raw']
            for name in config['topics']:
                env = json.loads((bag_root / name / 'environment.json').read_text())
                assert env == {'ROS_DOMAIN_ID': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                               'ROS_LOCALHOST_ONLY': '1' if name == 'imu' else '0'}
            if poses:
                assert config['topics']['uwb'] == ['/uwb/range', '/node/id',
                                                  '/cooperative_localization/poses_2d']
            archive = bag_root.with_suffix('.tar.gz')
            assert archive.exists() == (not empty)
            if not empty:
                with tarfile.open(archive) as tar:
                    assert len([n for n in tar.getnames() if n.endswith('/metadata.yaml')]) == len(config['topics'])

        for box in ('201', '202', '203'):
            command = select.command_for(box, '/worker.py', 'shared_run', 60,
                                         'uwb-imu', include_poses=box == '201')
            subprocess.run(['bash', '-n'], input=command, text=True, check=True)
            assert 'livox_ws' not in command
            assert ('zju_coop_ws' in command) == (box == '201')
            runnable = '\n'.join(line for line in command.splitlines() if not line.startswith('source '))
            runnable = runnable.replace('exec python3 -u', 'printf "%s\\n" python3 -u')
            process = subprocess.Popen(['bash', '-c', runnable], stdin=subprocess.PIPE,
                                       stdout=subprocess.PIPE, text=True)
            assert process.stdout.readline().strip() == select.READY
            assert process.poll() is None
            output, errors = process.communicate('GO\n', timeout=5)
            assert process.returncode == 0, errors
            assert f'-b\n{box}\n-m\nuwb-imu' in output
            assert ('-p' in output) == (box == '201')

    # 完整模式应直接调用原总控，不能混入精简录包参数或更改原文件。
    with patch.object(sys, 'argv', ['select', '-m', 'full', '-d', '30', '-r', 'keep_old', '-p']), \
            patch.object(select.os, 'execv', side_effect=SystemExit(0)) as execute, \
            redirect_stdout(io.StringIO()):
        try:
            select.main()
        except SystemExit as error:
            assert error.code == 0
    arguments = execute.call_args.args[1]
    assert Path(arguments[1]).name == 'record_three_boxes.py'
    assert arguments[2:] == ['--duration', '30.0', '--run-id', 'keep_old', '--include-poses']
    result = subprocess.run([sys.executable, str(tools / 'record_three_boxes_select_20261107.py'),
                             '-m', 'imu', '-p'], capture_output=True, text=True)
    assert result.returncode == 2 and 'imu模式只录车载IMU' in result.stderr
    print('PASS：精简录包选项、环境、到时保存、空话题拒绝、三盒放行及原完整程序入口。')


if __name__ == '__main__':
    main()
