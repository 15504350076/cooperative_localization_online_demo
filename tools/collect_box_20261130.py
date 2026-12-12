#!/usr/bin/env python3
"""合并盒端准备、短包、正式录制及收包；原录包入口保持不变。"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tarfile
import tempfile
import time


BASE = Path('/home/firefly/sensor_test')
HERE = Path(__file__).resolve().parent
CFG = Path('/home/firefly/imu_ws/install/gnss_uwb/share/gnss_uwb/config/params.yaml')
ROS = ['bash', '-c', 'source /opt/ros/humble/setup.bash && '
       'source /home/firefly/imu_ws/install/setup.bash && '
       'source /home/firefly/livox_ws/install/setup.bash && exec "$@"', 'collect-box']


class CommandParser(argparse.ArgumentParser):
    def error(self, message):
        self.print_usage()
        raise SystemExit(finish('有问题', '命令参数不正确，未执行采集操作', [message]))


def finish(label, message, reasons=(), phase=None):
    color = {'正常': '\033[1;32m', '有问题': '\033[1;31m', '需人工确认': '\033[1;33m'}[label] if sys.stdout.isatty() else ''
    reset = '\033[0m' if color else ''
    print('\n' + '=' * 60)
    if phase:
        print(f'{color}【{phase}】{reset}')
    print(f'{color}【{label}】{message}{reset}')
    for reason in reasons:
        print('  · ' + reason)
    print('=' * 60, flush=True)
    return {'正常': 0, '需人工确认': 2, '有问题': 1}[label]


def assess(result, observed_s=None):
    """只评价本盒来源；检查出数与保存，不把Header交集称为同步精度。"""
    issues, attention, own = [], [], []
    node = int(result['box']) - 200
    if result['missing_topics']:
        issues.append('没有录到：' + '、'.join(result['missing_topics']))
    if result['unfinished_bags']:
        issues.append('未完成保存：' + '、'.join(result['unfinished_bags']))
    if result['invalid_headers']:
        issues.append(f"无法解析的消息头：{result['invalid_headers']}条")
    if any(code not in (0, -2, 130) for code in result['return_codes']):
        issues.append('原生录包进程异常退出：' + str(result['return_codes']))
    selected = {t for group in result['groups'].values() for t in group['topics']}
    for topic, suffix in [('/uwb/range', f' | {node}->'),
                          ('/gnss/fix', f' | node_id={node}')]:
        if topic in selected and not any(k.startswith(topic + suffix) for k in result['streams']):
            issues.append(f'{topic}未录到本盒来源；其他盒的消息不能代替')
    # 原程序elapsed包含停止写盘的等待，不拿写盘耗时充当应采样时长。
    elapsed = min(result['duration_s'], result['recording_elapsed_s']) if observed_s is None else observed_s
    for key, value in result['streams'].items():
        if value['topic'] == '/uwb/range' and not key.startswith(f'/uwb/range | {node}->'):
            continue
        if value['topic'] == '/gnss/fix' and key != f'/gnss/fix | node_id={node}':
            continue
        own.append(value)
        if value['backward_count'] or value['zero_count']:
            issues.append(f"{key}：回退{value['backward_count']}次，最大{value['max_backward_ms']:.3f}毫秒，零时间{value['zero_count']}条")
        if value.get('last_gnss'):
            fix = value['last_gnss']
            if fix['status'] < 0 or not fix['position_finite']:
                issues.append(f'{key}：本机GNSS位置无效')
        if value['repeat_count']:
            attention.append(f"{key}：重复时间{value['repeat_count']}条")
        span = (value['max_ns'] - value['min_ns']) / 1e9
        # 秒级缺段/覆盖不足是排查提示，不作为定位精度或传感器频率验收指标。
        gap_limit_ms = 2000 if value['topic'] == '/gnss/fix' else 1000
        if value['max_gap_ms'] > gap_limit_ms:
            attention.append(f"{key}：最大相邻Header间隔{value['max_gap_ms']/1000:.3f}秒")
        if value['count'] < 2 or span < elapsed / 2:
            attention.append(f'{key}：仅{value["count"]}条，Header覆盖{span:.3f}秒，需查是否只录到一小段')
    if len(own) > 1 and max(v['min_ns'] for v in own) >= min(v['max_ns'] for v in own):
        attention.append('本盒各流没有共同Header区间；核对缺段和时基')
    return ('有问题' if issues else '需人工确认' if attention else '正常'), issues + attention


def show_result(session):
    log = (session / 'record.log').read_text(errors='replace')
    match = re.search(r'盒(?:201|202|203)检查目录：([^\n]+)', log)
    data = Path(match[1]) if match else None
    report = data / '检查结果.json' if data else None
    if not report or not report.is_file():
        return finish('有问题', '没有生成完整的本轮检查报告',
                      [f'查看日志：{session}/record.log'], phase='录制已结束，报告异常')
    result = json.loads(report.read_text())
    options = json.loads((session / '选项.json').read_text())
    scope = f'本轮选择：{options["sensors"]}；相机：' + ('三路' if options['camera'] else '不录')
    observed = None
    if (session / '停止请求.json').exists():
        stopped = json.loads((session / '停止请求.json').read_text())
        observed = min(options['duration'], stopped['monotonic'] - options['monotonic_start'])
    label, reasons = assess(result, observed)
    saved = not result['unfinished_bags'] and all(c in (0, -2, 130) for c in result['return_codes'])
    saving = '保存：已完成。' if saved else '保存：有异常，请核对未完成的bag和录包退出码。'
    summary = '\n'.join(['【录制已结束】', saving,
                         f'数据检查：【{label}】盒{result["box"]}本轮出数与保存检查', scope, *reasons,
                         f'详细统计：{data}/检查结果.txt',
                         '正常表示本轮基础出数与保存检查未发现上述异常；物理同步精度和RTK解状态另核对。']) + '\n'
    (session / '操作结果.txt').write_text(summary)
    return finish(label, f'盒{result["box"]}本轮出数与保存检查',
                  [saving, scope, *reasons, f'详细统计：{data}/检查结果.txt',
                   f'简明结论：{session}/操作结果.txt',
                   '本轮已结束，可以打包；未启动下一轮。' if saved else '本轮已结束，但保存异常；先核对日志及原包。'],
                  phase='录制已结束')


def worker(session):
    options = json.loads((session / '选项.json').read_text())
    signal.signal(signal.SIGINT, signal.default_int_handler)
    from preflight_box_sensors_20261130 import main as record
    sys.argv = ['preflight_box_sensors_20261130.py', '-b', options['box'],
                '-s', options['sensors'], '-d', str(options['duration']), '-o', str(BASE)]
    if options['camera']:
        sys.argv.append('-c')
    code = 1
    try:
        code = record()
        show_result(session)
    finally:
        (session / '保存结束.json').write_text(json.dumps({'exit_code': code}) + '\n')
    return code


def running(session):
    pid = int((session / 'main.pid').read_text())
    cmd = Path(f'/proc/{pid}/cmdline')
    return cmd.exists() and str(session).encode() in cmd.read_bytes()


def latest_export(box):
    """给201收包用的结构化清单；只读取已结束的本盒最近一轮。"""
    session = Path((BASE / f'formal_box{box}_最近.txt').read_text().strip())
    if not (session / '保存结束.json').is_file():
        raise ValueError(f'盒{box}最近一轮尚未保存结束，先在该盒运行wait')
    match = re.search(r'盒(?:201|202|203)检查目录：([^\n]+)', (session / 'record.log').read_text())
    if not match:
        raise ValueError(f'盒{box}日志中没有原包目录')
    data = Path(match[1])
    result = json.loads((data / '检查结果.json').read_text())
    if str(result['box']) != box:
        raise ValueError('清单盒号与目标盒不一致')
    archive = Path(str(data) + '.tar.gz')
    observed = None
    if (session / '停止请求.json').is_file():
        options = json.loads((session / '选项.json').read_text())
        stopped = json.loads((session / '停止请求.json').read_text())
        observed = min(options['duration'], stopped['monotonic'] - options['monotonic_start'])
    return dict(box=box, session=str(session), archive=str(archive), result=result,
                observed_s=observed, archive_bytes=archive.stat().st_size,
                start_utc=(session / '本盒开始时系统UTC.txt').read_text().strip())


def collect(boxes):
    """201自动收取各盒最近一轮；每个外部SSH/文件输入在这里处理失败。"""
    folder = Path(tempfile.mkdtemp(prefix='collected_' + datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_'), dir=BASE))
    env = dict(os.environ)
    agent = Path.home() / '.ssh/agent.env'
    if not env.get('SSH_AUTH_SOCK') and agent.is_file():
        for line in agent.read_text().splitlines():
            if line.startswith('SSH_AUTH_SOCK='):
                env['SSH_AUTH_SOCK'] = line.split('=', 1)[1].split(';', 1)[0].strip('\"\'')
    rows = []
    for box in boxes:
        row = dict(box=box, collected=False)
        print(f'【收盒{box}】自动核对并打包最近一轮，请等待。', flush=True)
        prefix = [] if box == '201' else ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', f'firefly@192.168.2.{box}']

        def invoke(arguments):
            command = ['python3', str(HERE / 'collect_box_20261130.py'), *arguments]
            return subprocess.run(prefix + [shlex.join(command)] if prefix else command,
                                  env=env, text=True, capture_output=True)

        try:
            packed = invoke(['pack'])
            print(packed.stdout + packed.stderr, end='', flush=True)
            if packed.returncode not in (0, 2):
                raise ValueError('打包未完成；查看上方原因。认证失败时在201运行 . "$HOME/.ssh/load_agent.sh" 后重试')
            exported = invoke(['_export', box])
            if exported.returncode:
                raise ValueError(exported.stderr or exported.stdout)
            info = json.loads(exported.stdout)
            source = info['archive']
            target = folder / Path(source).name
            print(f'【正在收取盒{box}】{target.name}；{info["archive_bytes"]/2**20:.2f} MiB。大包可能需要较长时间，请等待最终结论。', flush=True)
            for source_name, destination in [(source, target), (source + '.sha256', Path(str(target) + '.sha256'))]:
                if box == '201':
                    # 两者均在201同一sensor_test分区，硬链接不再占一份大包空间。
                    os.link(source_name, destination)
                else:
                    subprocess.run(['scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                                    f'firefly@192.168.2.{box}:{source_name}', str(destination)],
                                   env=env, check=True)
            expected = Path(str(target) + '.sha256').read_text().split()[0]
            digest = hashlib.sha256()
            with target.open('rb') as source_file:
                for block in iter(lambda: source_file.read(1024 * 1024), b''):
                    digest.update(block)
            if digest.hexdigest() != expected:
                raise ValueError('收回文件SHA256不一致；保留源文件，重新收取')
            quality, reasons = assess(info['result'], info.get('observed_s'))
            row.update(collected=True, filename=target.name, sha256=expected,
                       source_session=info['session'], start_utc=info['start_utc'],
                       data_quality=quality, data_issues=reasons)
            print(f'【盒{box}收包校验通过】{target.name}；数据检查【{quality}】', flush=True)
        except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
            row['error'] = str(error)
            print(f'【盒{box}收包失败】{error}', flush=True)
        rows.append(row)
    (folder / '收包清单.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2) + '\n')
    shutil.copy2(Path(__file__).resolve(), folder / '检查下载.py')
    lines = [f'盒{v["box"]}：' + (f'校验通过；数据【{v["data_quality"]}】；{v["filename"]}；开始UTC {v["start_utc"]}'
                                 if v['collected'] else '收包失败：' + v['error']) for v in rows]
    (folder / '收包清单.txt').write_text('\n'.join(lines) + '\n只核对收包与文件校验；具体数据问题见原包报告，不因传输成功而改变。\n')
    failed = any(not v['collected'] for v in rows)
    return finish('有问题' if failed else '正常', '收包操作结束；校验通过的源文件全部保留',
                  [*lines, f'在201的MobaXterm文件栏下载整个文件夹：{folder}',
                   '这里只表示收包及SHA256校验结果；数据质量另列，不保证没有缺帧或时间异常。'],
                  phase='收包已结束')


def verify_download():
    rows = json.loads(Path('收包清单.json').read_text(encoding='utf-8'))
    failures = []
    for row in rows:
        if not row['collected']:
            failures.append(f'盒{row["box"]}在源端未收取成功：' + row['error'])
            continue
        path = Path(row['filename'])
        if not path.is_file():
            failures.append(f'盒{row["box"]}本地文件缺失：{path}')
            continue
        digest = hashlib.sha256()
        with path.open('rb') as source:
            for block in iter(lambda: source.read(1024 * 1024), b''):
                digest.update(block)
        if digest.hexdigest() != row['sha256']:
            failures.append(f'盒{row["box"]}SHA256不一致：{path}')
        else:
            print(f'【盒{row["box"]}下载校验通过】{path}', flush=True)
    return finish('有问题' if failures or not rows else '正常',
                  '下载校验完成；仅核对文件齐全和SHA256，数据结论见原包报告', failures,
                  phase='下载校验已结束')


def main():
    if len(sys.argv) == 3 and sys.argv[1] == '_record':
        return worker(Path(sys.argv[2]))
    if len(sys.argv) == 3 and sys.argv[1] == '_export':
        print(json.dumps(latest_export(sys.argv[2]), ensure_ascii=False))
        return 0
    parser = CommandParser(description=__doc__)
    parser.add_argument('action', choices=['prepare', 'check', 'start', 'status', 'wait', 'stop', 'pack', 'collect', 'verify'],
                        help='准备并短测/只短测/正式录制/看状态/等待结束/停止保存/打包/201自动收包/电脑校验下载')
    parser.add_argument('-d', '--duration', type=float, help='秒数，短测默认10，正式默认600')
    parser.add_argument('-s', '--sensors', default='uwb,imu,livox,gnss', help='原传感器选择，逗号分隔')
    parser.add_argument('-n', '--no-camera', action='store_true', help='201/202本轮不录相机；203自动跳过')
    parser.add_argument('-b', '--boxes', default='201,202,203', help='仅collect：收哪些盒，默认201,202,203')
    args = parser.parse_args()
    if args.action == 'verify':
        return verify_download()
    if not set(args.sensors.split(',')) <= {'uwb', 'imu', 'livox', 'gnss'}:
        parser.error('-s只能选择uwb,imu,livox,gnss，用逗号分隔')
    duration = args.duration if args.duration is not None else (600 if args.action == 'start' else 10)
    if not math.isfinite(duration) or duration < 1:
        parser.error('-d至少1秒且为有限数值')
    addresses = subprocess.check_output(['hostname', '-I'], text=True).strip()
    boxes = set(re.findall(r'\b192\.168\.(?:1|2)\.(201|202|203)\b', addresses))
    if len(boxes) != 1:
        return finish('有问题', '无法唯一识别当前盒号，请在目标盒SSH终端执行', [addresses])
    box = boxes.pop()
    camera = box != '203' and not args.no_camera
    BASE.mkdir(parents=True, exist_ok=True)
    pointer = BASE / f'formal_box{box}_最近.txt'
    print(f'当前盒{box}：{addresses}；可用磁盘{shutil.disk_usage(BASE).free/2**30:.2f} GiB', flush=True)
    if args.action == 'collect':
        if box != '201':
            return finish('有问题', 'collect只在201运行；先exit返回201，不在202或203收包')
        boxes = args.boxes.split(',')
        if not boxes or any(v not in ('201', '202', '203') for v in boxes) or len(boxes) != len(set(boxes)):
            parser.error('-b按201,202,203填写，不留空、不重复；两盒时可用-b 201,203')
        return collect(boxes)

    if args.action in ('prepare', 'check', 'start'):
        existing = subprocess.run(['pgrep', '-af', '[r]os2 bag record|[p]reflight_box_sensors_20261130|[c]ollect_box_20261130.py _record'],
                                  text=True, capture_output=True)
        if existing.returncode == 0:
            return finish('有问题', '已有录包进程，本次未重复启动或切换时间源', [existing.stdout.strip()])
        if args.action == 'prepare':
            from uwb_transport_20261130 import uwb_env
            selected = set(args.sensors.split(','))
            devices = (['/dev/ttyS4'] if 'imu' in selected else []) + (
                ['/dev/ttyS5', '/dev/ttyS6'] if selected & {'uwb', 'gnss'} else [])
            if camera:
                devices += ['/dev/video33', '/dev/video42', '/dev/video51']
            missing = [p for p in devices if not Path(p).exists()]
            if missing:
                return finish('有问题', '所需设备接口缺失，尚未启动或短测', missing)
            logs = BASE / '启动日志'
            logs.mkdir(exist_ok=True)
            for name, local, needed in [('gnss_uwb', '0', bool(selected & {'uwb', 'gnss'})),
                                         ('navcore', '1', 'imu' in selected)]:
                if not needed:
                    continue
                found = subprocess.run(['pgrep', '-f', f'/{name}( |$)|{name}_launch[.]py'], capture_output=True)
                if found.returncode == 0:
                    print(name + '已运行，跳过启动', flush=True)
                else:
                    with (logs / f'{name}.log').open('ab') as log:
                        subprocess.Popen(ROS + ['ros2', 'launch', name, f'{name}_launch.py'],
                            env=uwb_env() if name == 'gnss_uwb' else dict(os.environ,
                                     ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY=local,
                                     RMW_IMPLEMENTATION='rmw_fastrtps_cpp'),
                            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            if camera and box == '202' and subprocess.run(
                    ['systemctl', 'show', 'v4l2_to_yuv_ros2.service', '-p', 'LoadState', '--value'],
                    text=True, capture_output=True).stdout.strip() == 'loaded':
                if subprocess.run(['systemctl', 'is-active', '--quiet', 'v4l2_to_yuv_ros2.service']).returncode != 0:
                    subprocess.run(['sudo', '-n', 'systemctl', 'start', 'v4l2_to_yuv_ros2.service'], check=True)
                print('202相机由自启动服务管理，不另起相机进程。', flush=True)
            elif camera and box == '202' and subprocess.run(
                    ['fuser', '/dev/video33', '/dev/video42', '/dev/video51'], capture_output=True).returncode != 0:
                folder = Path(tempfile.mkdtemp(prefix='camera202_', dir=BASE))
                command = ['/opt/v4l2_yuv_ros2_clean_20261128/Install/Bin/v4l2_to_yuv_ros2',
                           '--format', 'jpeg', '--jpeg-quality', '90']
                for number in [33, 42, 51]:
                    command += [f'/dev/video{number}', f'/box202/camera_video{number}/image_nv12/compressed', '1280', '720', '20']
                with (folder / 'camera.log').open('wb') as log:
                    process = subprocess.Popen(ROS + command, cwd=folder,
                        env=dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp'),
                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                (folder / 'publisher.pid').write_text(str(process.pid) + '\n')
                print('202三路JPEG启动日志：' + str(folder / 'camera.log'), flush=True)
            if selected & {'uwb', 'gnss'}:
                subprocess.run(ROS + ['python3', str(HERE / 'auto_select_pps_20261130.py'), '-d', '10'], check=True)
            print('不重启自启动的Livox、201/202相机或授时服务；接下来用实包核对出数。', flush=True)

        session = Path(tempfile.mkdtemp(prefix=f'formal_start_box{box}_' + datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_'), dir=BASE))
        options = dict(box=box, sensors=args.sensors, duration=duration, camera=camera,
                       monotonic_start=time.monotonic())
        (session / '选项.json').write_text(json.dumps(options, ensure_ascii=False) + '\n')
        if CFG.exists():
            shutil.copy2(CFG, session / 'gnss_uwb_配置文件副本.yaml')
        (session / '本盒开始时系统UTC.txt').write_text(datetime.now(timezone.utc).isoformat() + '\n')
        versions = []
        for filename in ['collect_box_20261130.py', 'preflight_box_sensors_20261130.py',
                         'record_box_uwb_imu_livox.py', 'auto_select_pps_20261130.py',
                         'uwb_transport_20261130.py', 'uwb_transport.json', 'uwb_fastdds_mesh.xml']:
            path = HERE / filename
            if not path.exists():
                continue
            versions.append(hashlib.sha256(path.read_bytes()).hexdigest() + '  ' + str(path))
        (session / '安装程序版本.sha256').write_text('\n'.join(versions) + '\n')
        with (session / 'record.log').open('wb') as log:
            process = subprocess.Popen(ROS + ['python3', '-u', str(Path(__file__).resolve()), '_record', str(session)],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        (session / 'main.pid').write_text(str(process.pid) + '\n')
        pointer.write_text(str(session) + '\n')
        print(f'本轮日志：{session}/record.log', flush=True)
        if args.action == 'start':
            time.sleep(1)
            if process.poll() is not None:
                return show_result(session)
            return finish('需人工确认', f'盒{box}已提交后台录制，最长{duration:g}秒；尚未完成数据检查',
                          ['返回命令提示符不代表录完；后台到时后不会主动向这个终端弹出结论。',
                           f'一直看到结束：python3 {Path(__file__).resolve()} wait',
                           '只查一次用status；提前结束并等保存用stop。'],
                          phase='后台任务运行中，尚未结束')
        try:
            while process.poll() is None:
                time.sleep(1)
        except KeyboardInterrupt:
            (session / '停止请求.json').write_text(json.dumps({'monotonic': time.monotonic()}) + '\n')
            process.send_signal(signal.SIGINT)
            print('正在保存；请等待，不要再次按Ctrl+C。', flush=True)
            process.wait()
        return show_result(session)

    if not pointer.is_file():
        return finish('有问题', '本盒没有新入口的录制记录，请先prepare或start')
    session = Path(pointer.read_text().strip())
    done = (session / '保存结束.json').is_file()
    active = running(session) if not done else False
    if args.action in ('stop', 'wait') and active:
        if args.action == 'stop':
            (session / '停止请求.json').write_text(json.dumps({'monotonic': time.monotonic()}) + '\n')
            os.kill(int((session / 'main.pid').read_text()), signal.SIGINT)
            print('【正在停止并保存】已通知本轮录包结束；传感器继续运行，请勿断电。', flush=True)
        else:
            print('【等待本轮结束】不提前停录；到时保存完后，本窗口会显示最终结论。', flush=True)
        while running(session) and not (session / '保存结束.json').is_file():
            print('【尚未结束】正在停止并保存，请等待……' if (session / '停止请求.json').exists()
                  else '【尚未结束】后台仍在录制或保存，请等待……', flush=True)
            time.sleep(3)
        active = False
    if active:
        options = json.loads((session / '选项.json').read_text())
        elapsed = min(options['duration'], max(0, time.monotonic() - options['monotonic_start']))
        minutes, seconds = divmod(int(elapsed), 60)
        return finish('需人工确认', '本轮仍在录制或保存，尚无最终数据结论',
                      [f'本轮已运行：{minutes:02d}:{seconds:02d}（分:秒；最终共同时间以消息头核对）',
                       f'日志：{session}/record.log', '要一直等到结束：将命令末尾改为wait；提前结束用stop。'],
                      phase='尚未结束')
    if not (session / '保存结束.json').is_file():
        return finish('有问题', '录制进程已退出但保存结束标记缺失',
                      [f'查看日志：{session}/record.log'], phase='进程已退出，保存异常')
    result_code = show_result(session)
    if args.action != 'pack':
        return result_code
    match = re.search(r'盒(?:201|202|203)检查目录：([^\n]+)', (session / 'record.log').read_text(errors='replace'))
    if not match:
        return finish('有问题', '没有原包目录，无法打包')
    data = Path(match[1])
    archive = Path(str(data) + '.tar.gz')
    if archive.exists():
        return finish('需人工确认', '同名压缩包已存在，本次不覆盖；请核对已有文件', [str(archive)])
    needed = sum(p.stat().st_size for folder in (data, session) for p in folder.rglob('*') if p.is_file())
    if shutil.disk_usage(BASE).free < needed:
        return finish('有问题', '按原数据大小预留打包空间仍不足；先收回已有数据', [f'需预留约{needed/2**30:.2f} GiB'])
    with tarfile.open(archive, 'x:gz') as output:
        output.add(data, arcname=data.name)
        output.add(session, arcname=session.name)
    digest = hashlib.sha256()
    with archive.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(block)
    Path(str(archive) + '.sha256').write_text(digest.hexdigest() + '  ' + archive.name + '\n')
    return finish('正常' if result_code == 0 else '需人工确认', '打包完成；原始文件保留',
                  [str(archive), '一起下载同名.sha256；数据质量结论见上方，不因打包完成而改变'],
                  phase='打包已完成')


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        if len(sys.argv) > 1 and sys.argv[1] == 'collect':
            raise SystemExit(finish('需人工确认', '收包已中断；源包保留，当前目标可能未收齐，重新collect会另建目录'))
        raise SystemExit(finish('需人工确认', '已退出当前等待；后台保存可能仍在继续，请用status查看'))
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        raise SystemExit(finish('有问题', '本步未完成', [str(error)]))
