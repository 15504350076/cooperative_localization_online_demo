#!/usr/bin/env python3
"""真实子进程检查手动停止、到时保存、三盒收包；ROS和网络用本地命令替身。"""

from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
from unittest.mock import patch

import record_three_boxes as original
import record_three_boxes_manual_20261121 as manual


def main():
    tools = Path(__file__).resolve().parent
    script = tools / 'record_three_boxes_manual_20261121.py'
    with tempfile.TemporaryDirectory(prefix='manual recording test ') as temporary:
        root = Path(temporary)
        commands = root / 'bin'
        commands.mkdir()
        programs = {
            'ssh': "import os,sys\nos.execvp('bash',['bash','-c',sys.argv[-1]])\n",
            'scp': '''import pathlib,shutil,sys
args=sys.argv[1:]
while args and args[0]=='-o': args=args[2:]
destination=args[-1].split(':',1)[-1]
for name in args[:-1]:
    source=pathlib.Path(name.split(':',1)[-1])
    shutil.copy(source,destination)
''',
            'pgrep': 'import os\nprint(os.getppid())\n',
            'ros2': '''import json,os,pathlib,signal,sqlite3,sys,time
args=sys.argv[1:]
if args[:2]==['bag','info']:
    print((pathlib.Path(args[2])/'metadata.yaml').read_text())
    sys.exit(0)
i=args.index('--output'); bag=pathlib.Path(args[i+1]); topics=args[i+2:]
if os.environ.get('FAIL_LIDAR') and '/livox/lidar' in topics: sys.exit(7)
bag.mkdir()
db=sqlite3.connect(bag/'data.db3')
db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT)')
db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER)')
for n,topic in enumerate(topics,1):
    db.execute('INSERT INTO topics VALUES(?,?)',(n,topic))
signal.signal(signal.SIGINT,lambda *args: sys.exit(0))
try:
    while True:
        for n in range(1,len(topics)+1):
            db.execute('INSERT INTO messages(topic_id) VALUES(?)',(n,))
        db.commit(); time.sleep(.01)
finally:
    counts=dict(db.execute('SELECT t.name,COUNT(m.id) FROM topics t LEFT JOIN messages m '
                          'ON m.topic_id=t.id GROUP BY t.id'))
    db.close()
    (bag/'metadata.yaml').write_text(json.dumps(counts))
''',
        }
        for name, body in programs.items():
            executable = commands / name
            executable.write_text(f'#!{sys.executable}\n' + body)
            executable.chmod(0o755)
        environment = dict(os.environ, PATH=str(commands) + os.pathsep + os.environ['PATH'],
                           RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
        command_for = original.command_for

        def without_ros_sources(*args):
            return '\n'.join(line for line in command_for(*args).splitlines()
                             if not line.startswith('source '))

        for case in ('manual', 'ctrl_c', 'limit', 'missing'):
            output = root / case
            control_errors = []

            def controller():
                try:
                    run = output / f'three_boxes_manual_{case}'
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        logs = list(run.glob('box*.log'))
                        if len(logs) == 3 and all(manual.RECORDING in p.read_text() for p in logs):
                            break
                        time.sleep(.02)
                    else:
                        raise AssertionError('three box workers did not start')
                    time.sleep(.2)
                    if case == 'ctrl_c':
                        os.kill(os.getpid(), signal.SIGINT)
                    else:
                        result = subprocess.run([sys.executable, str(script), '-s', '-o', str(output)],
                                                capture_output=True, text=True, timeout=5)
                        assert result.returncode == 0, result.stdout + result.stderr
                        assert '已提交停止请求' in result.stdout
                except BaseException as error:
                    control_errors.append(error)

            controller_thread = threading.Thread(target=controller) if case in ('manual', 'ctrl_c') else None
            if controller_thread:
                controller_thread.start()
            arguments = ['manual', '-o', str(output), '-r', case,
                         '-d', '4' if controller_thread else '.6', '-p']
            failed = False
            with patch.dict(os.environ, dict(environment, FAIL_LIDAR='1') if case == 'missing' else environment,
                            clear=True), patch.object(original, 'command_for', without_ros_sources), \
                    patch.object(sys, 'argv', arguments), redirect_stdout(io.StringIO()) as console:
                try:
                    assert manual.main() == 0
                except RuntimeError as error:
                    assert case == 'missing', str(error)
                    assert '失败' in str(error)
                    failed = True
            if controller_thread:
                controller_thread.join(timeout=10)
                assert not controller_thread.is_alive()
                assert not control_errors, control_errors
            run = output / f'three_boxes_manual_{case}'
            assert not (output / manual.CURRENT).exists()
            assert failed == (case == 'missing')
            if failed:
                assert not run.with_suffix('.tar.gz').exists()
                continue
            assert '三盒录包进程已启动' in console.getvalue()
            assert '最终压缩包' in console.getvalue()
            expected = 'manual' if controller_thread else 'duration_limit'
            for box in ('201', '202', '203'):
                archive = run / f'uwb_imu_livox_v{box}_{case}.tar.gz'
                prefix = archive.name[:-7]
                with tarfile.open(archive) as tar:
                    config = json.load(tar.extractfile(prefix + '/录制内容.json'))
                    assert config['stop_reason'] == expected, config
                    assert 0 < config['recording_elapsed_s'] < 4
                    assert config['topics']['imu'] == ['/imu/raw']
                    assert config['topics']['livox'] == ['/livox/lidar', '/livox/imu']
                    assert ('/cooperative_localization/poses_2d' in config['topics']['uwb']) == (box == '201')
                    for stream in ('uwb', 'imu', 'livox'):
                        counts = json.load(tar.extractfile(prefix + f'/{stream}/metadata.yaml'))
                        assert all(count > 0 for count in counts.values()), counts
            with tarfile.open(run.with_suffix('.tar.gz')) as tar:
                assert len([p for p in tar.getnames() if p.endswith('.tar.gz')]) == 3

        # 控制输入EOF不立即终止本盒，仍录到上限并正常关闭数据库。
        result = subprocess.run([sys.executable, str(script), '-b', '201', '-d', '.4',
                                 '-r', 'eof', '-o', str(root / 'eof')],
                                env=environment, stdin=subprocess.DEVNULL,
                                capture_output=True, text=True, timeout=10)
        assert result.returncode == 0, result.stdout + result.stderr
        config = json.loads((root / 'eof/uwb_imu_livox_v201_eof/录制内容.json').read_text())
        assert config['stop_reason'] == 'duration_limit'
        result = subprocess.run([sys.executable, str(script), '-s', '-o', str(root / 'eof')],
                                capture_output=True, text=True)
        assert result.returncode == 1 and '当前没有' in result.stdout
        for value in ('0', 'nan', 'inf'):
            result = subprocess.run([sys.executable, str(script), '-d', value],
                                    capture_output=True, text=True)
            assert result.returncode == 2 and '有限正数' in result.stderr
    print('PASS：停止命令、Ctrl+C、时长上限、EOF、三盒九路写盘、位置选项、失败保留及收包打包。')
    print('范围：本地真实子进程和数据库文件；未连接ROS传感器或真实SSH网络。')


if __name__ == '__main__':
    main()
