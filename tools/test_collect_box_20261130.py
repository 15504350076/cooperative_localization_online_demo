#!/usr/bin/env python3
"""复用实测统计验证结论，并用隔离子进程验证启停、保存、打包。"""
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path
import signal
import shlex
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from unittest.mock import patch

import collect_box_20261130 as app


def main():
    root = Path(__file__).resolve().parents[1]
    actual = root / 'data/field_support_20261130/sensors_recheck_20261130_162637'
    for box in ['201', '202', '203']:
        data = json.loads((actual / '恢复后' / box / '检查结果.json').read_text())
        label, reasons = app.assess(data)
        assert label != '正常', (box, reasons)
        if box == '201':
            assert any('回退' in text for text in reasons) and any('camera_video51' in text for text in reasons)
        if box == '202':
            assert any('覆盖' in text or '间隔' in text for text in reasons)

    clean = json.loads((actual / '201_IMU单组/检查结果.json').read_text())
    assert app.assess(clean)[0] == '正常'
    saving_delay = deepcopy(clean)
    saving_delay['recording_elapsed_s'] += 30
    assert app.assess(saving_delay)[0] == '正常', '停止写盘等待不能造成全流覆盖不足的假告警'
    remote = deepcopy(clean)
    remote['groups']['uwb_gnss'] = {'topics': ['/gnss/fix', '/uwb/range']}
    remote['streams']['/gnss/fix | node_id=2'] = dict(next(iter(clean['streams'].values())), topic='/gnss/fix')
    remote['streams']['/uwb/range | 2->1'] = dict(next(iter(clean['streams'].values())), topic='/uwb/range')
    label, reasons = app.assess(remote)
    assert label == '有问题' and sum('未录到本盒来源' in r for r in reasons) == 2
    broken = deepcopy(clean)
    broken['unfinished_bags'] = ['imu_camera']
    assert app.assess(broken)[0] == '有问题'
    invalid = subprocess.run([sys.executable, str(Path(app.__file__)), 'check', '-d', '0'],
                             text=True, capture_output=True)
    assert invalid.returncode == 1 and invalid.stdout.count('【有问题】') == 1

    with TemporaryDirectory() as folder:
        base = Path(folder)
        fake = base / 'fake_worker.py'
        # 按实际后台工作进程协议写出目录、原包、报告和保存标记。
        fake.write_text('''import json, pathlib, signal, sys, time
session = pathlib.Path(sys.argv[-1])
data = session.parent / (session.name + '_bag')
data.mkdir()
(data/'imu_camera').mkdir()
(data/'imu_camera/metadata.yaml').write_text('test')
(data/'raw.db3').write_bytes(b'original sensor bytes')
print('盒201检查目录：'+str(data), flush=True)
stopped = False
def stop(sig, frame):
    global stopped
    stopped = True
signal.signal(signal.SIGINT, stop)
started = time.monotonic()
duration = json.loads((session/'选项.json').read_text())['duration']
while not stopped and time.monotonic() - started < duration:
    time.sleep(.02)
time.sleep(.1)
(data/'检查结果.json').write_text((session.parent/'fixture.json').read_text())
(data/'检查结果.txt').write_text('test report')
(session/'保存结束.json').write_text('{"exit_code":0}')
''')
        (base / 'fixture.json').write_text(json.dumps(clean))
        real_popen = subprocess.Popen
        processes = []

        def start_fake(command, **options):
            process = real_popen([sys.executable, '-u', str(fake), command[-1]], **options)
            processes.append(process)
            return process

        def run_action(*args):
            with patch.object(sys, 'argv', ['collect_box_20261130.py', *args]):
                with redirect_stdout(io.StringIO()) as output:
                    code = app.main()
            return code, output.getvalue()

        with patch.object(app, 'BASE', base), patch.object(app, 'CFG', base/'params.yaml'), \
             patch.object(app.subprocess, 'check_output', return_value='192.168.1.201 '), \
             patch.object(app.subprocess, 'run', return_value=subprocess.CompletedProcess([], 1, '', '')), \
             patch.object(app.subprocess, 'Popen', side_effect=start_fake):
            code, output = run_action('start', '-n', '-s', 'imu')
            assert code == 2 and '尚未结束' in output
            session = Path((base/'formal_box201_最近.txt').read_text().strip())
            began = (session/'本盒开始时系统UTC.txt').read_bytes()
            assert '仍在录制或保存' in run_action('status')[1]
            assert '本轮已运行：' in run_action('status')[1]
            code, output = run_action('stop')
            assert code == 0 and '【录制已结束】' in output and '保存：已完成' in output
            assert (session/'本盒开始时系统UTC.txt').read_bytes() == began
            assert run_action('status')[0] == 0
            assert run_action('pack')[0] == 0
            archive = next(base.glob('*.tar.gz'))
            before = hashlib.sha256(archive.read_bytes()).hexdigest()
            assert run_action('pack')[0] == 2
            assert hashlib.sha256(archive.read_bytes()).hexdigest() == before
            assert next(base.glob('*_bag/raw.db3')).read_bytes() == b'original sensor bytes'
            code, output = run_action('start', '-n', '-s', 'imu', '-d', '2')
            assert code == 2
            code, output = run_action('wait')
            assert code == 0 and '【等待本轮结束】' in output and '【录制已结束】' in output
            latest = Path((base/'formal_box201_最近.txt').read_text().strip())
            assert not (latest/'停止请求.json').exists(), 'wait不能提前通知停止'
            assert '\033[' not in (latest/'操作结果.txt').read_text(), '保存文本不含终端控制码'
        for process in processes:
            process.wait(timeout=5)

        exports = {}
        for box in ['201', '202', '203']:
            source = base / f'automatic_box{box}.tar.gz'
            shutil.copy2(archive, source)
            Path(str(source)+'.sha256').write_text(hashlib.sha256(source.read_bytes()).hexdigest()+'  '+source.name+'\n')
            exports[box] = dict(box=box, archive=str(source), result=dict(clean, box=box),
                                archive_bytes=source.stat().st_size,
                                session=f'box{box}_existing_session', start_utc='2026-11-30T00:00:00Z')

        def transport(command, **options):
            if command[0] == 'scp':
                source = command[-2].split(':', 1)[1]
                shutil.copy2(source, command[-1])
                return subprocess.CompletedProcess(command, 0)
            args = shlex.split(command[-1]) if command[0] == 'ssh' else command
            if command[0] == 'ssh':
                assert 'firefly@192.168.2.202' in command or 'firefly@192.168.2.203' in command
            if args[-1] == 'pack':
                return subprocess.CompletedProcess(command, 2, '已有包，不覆盖\n', '')
            assert args[-2] == '_export'
            return subprocess.CompletedProcess(command, 0, json.dumps(exports[args[-1]]), '')

        with patch.object(app, 'BASE', base), patch.object(app.subprocess, 'run', side_effect=transport):
            with redirect_stdout(io.StringIO()):
                assert app.collect(['201', '202', '203']) == 0
            manifest = next(base.glob('collected_*/收包清单.json'))
            assert all(v['collected'] for v in json.loads(manifest.read_text()))
            first_row = json.loads(manifest.read_text())[0]
            assert (manifest.parent/first_row['filename']).stat().st_ino == Path(exports['201']['archive']).stat().st_ino
            Path(exports['203']['archive']+'.sha256').write_text('f'*64+'  corrupt_expected\n')
            with redirect_stdout(io.StringIO()) as output:
                assert app.collect(['201', '202', '203']) == 1
            assert 'SHA256不一致' in output.getvalue(), '校验失败不能报收包正常'
        downloaded = subprocess.run([sys.executable, str(manifest.parent/'检查下载.py'), 'verify'],
                                    cwd=manifest.parent, text=True, capture_output=True)
        assert downloaded.returncode == 0 and '下载校验已结束' in downloaded.stdout
        (manifest.parent / json.loads(manifest.read_text())[0]['filename']).unlink()
        downloaded = subprocess.run([sys.executable, str(manifest.parent/'检查下载.py'), 'verify'],
                                    cwd=manifest.parent, text=True, capture_output=True)
        assert downloaded.returncode == 1 and '本地文件缺失' in downloaded.stdout
    class Terminal(io.StringIO):
        def isatty(self):
            return True
    with redirect_stdout(Terminal()) as output:
        app.finish('有问题', '测试', phase='录制已结束')
    assert '\033[1;31m' in output.getvalue() and '【录制已结束】' in output.getvalue()
    print('PASS：本盒质量/保存/启停/wait/颜色；201自动三盒收包、SHA失败与缺包报错、电脑无ROS校验、打包不覆盖及原数据不变。')


if __name__ == '__main__':
    main()
