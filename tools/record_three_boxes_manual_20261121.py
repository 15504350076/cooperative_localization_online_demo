#!/usr/bin/env python3
"""201现场手动录包：开始后用-s统一停止三盒，-d为最长录制秒数。

复用原完整录包的环境、话题、正常停止和打包函数，不修改旧入口。
只操作录包进程；不连接平台控制系统，不启停驱动或授时服务。
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
from pathlib import Path
import re
import select
import shlex
import signal
import subprocess
import sys
import tarfile
import threading
import time


CURRENT = '现场手动录包_当前目录.txt'
STOP = '停止录制'
RECORDING = 'FIELD_BOX_RECORDING'


def record_box(args):
    """接收本轮STOP，正常关闭三个bag；输入断开时仍受时长上限约束。"""
    from record_box_uwb_imu_livox import (
        IMU_TOPICS, LIVOX_TOPICS, UWB_TOPICS, env_for, livox_rmw, stop_process,
    )

    rmw = livox_rmw()
    if rmw is None:
        return 2
    root = args.output_dir / f'uwb_imu_livox_v{args.box_id}_{args.run_id}'
    root.mkdir(parents=True, exist_ok=False)
    topics = {'uwb': UWB_TOPICS + (
        ['/node/id', '/cooperative_localization/poses_2d'] if args.include_poses else []),
        'imu': IMU_TOPICS, 'livox': LIVOX_TOPICS}
    environments = {'uwb': env_for('0', 'rmw_fastrtps_cpp'),
                    'imu': env_for('1', 'rmw_fastrtps_cpp'),
                    'livox': env_for('1', rmw)}
    stopped = threading.Event()
    previous = signal.signal(signal.SIGINT, lambda *_: stopped.set())
    processes, logs = [], []
    started = time.monotonic()
    try:
        for name, names in topics.items():
            log = (root / f'{name}_record.log').open('wb')
            logs.append(log)
            processes.append(subprocess.Popen(
                ['ros2', 'bag', 'record', '--output', str(root / name), *names],
                env=environments[name], stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True))
        started = time.monotonic()
        print(f'{RECORDING} 盒{args.box_id}，上限{args.duration:g}秒', flush=True)
        control_open = True
        while not stopped.is_set():
            remaining = args.duration - (time.monotonic() - started)
            if remaining <= 0:
                break
            if control_open:
                if select.select([sys.stdin], [], [], min(.2, remaining))[0]:
                    line = sys.stdin.readline()
                    if not line:
                        control_open = False
                    elif line.strip() == 'STOP':
                        stopped.set()
            else:
                stopped.wait(min(.2, remaining))
    finally:
        elapsed = time.monotonic() - started
        print(f'盒{args.box_id}停止录制，正在保存三个bag。', flush=True)
        with ThreadPoolExecutor(max_workers=3) as pool:
            list(pool.map(stop_process, processes))
        for log in logs:
            log.close()

    # SIGINT只提出停止请求，保存和压缩期间重复操作不会打断写盘。
    (root / '录制内容.json').write_text(json.dumps({
        'box_id': args.box_id, 'max_duration_s': args.duration,
        'recording_elapsed_s': elapsed, 'topics': topics,
        'stop_reason': 'manual' if stopped.is_set() else 'duration_limit',
    }, ensure_ascii=False, indent=2) + '\n')
    missing = [name for name in topics if not (root / name / 'metadata.yaml').is_file()]
    if missing:
        print(f'盒{args.box_id}保存失败，缺少metadata：{missing}；原文件保留：{root}', flush=True)
        return 1
    for name in topics:
        subprocess.run(['ros2', 'bag', 'info', str(root / name)], check=True)
    archive = root.with_suffix('.tar.gz')
    with tarfile.open(archive, 'w:gz', compresslevel=1) as tar:
        tar.add(root, arcname=root.name)
    print(f'本盒压缩包：{archive}', flush=True)
    signal.signal(signal.SIGINT, previous)
    return 0


def record_three_boxes(args, parser):
    from record_three_boxes import HOSTS, READY, SSH, command_for, pack_results

    args.output_dir.mkdir(parents=True, exist_ok=True)
    current = args.output_dir / CURRENT
    if current.exists():
        parser.error('已有现场手动录包记录；先用-s停止并等待最终压缩包，检查现场录包.log。')
    script = Path(__file__).resolve()
    original = script.with_name('record_box_uwb_imu_livox.py')
    if not original.is_file():
        parser.error('请将原record_box_uwb_imu_livox.py与本脚本放在同一目录')
    root = args.output_dir / f'three_boxes_manual_{args.run_id}'
    root.mkdir(exist_ok=False)
    current.write_text(str(root) + '\n')
    stop = root / STOP
    requested = threading.Event()
    previous = signal.signal(signal.SIGINT, lambda *_: requested.set())
    processes, logs = {}, {}
    try:
        def prepare(host):
            subprocess.run(SSH + [host, 'mkdir -p ' + shlex.quote(str(args.output_dir))],
                           check=True, start_new_session=True)
            subprocess.run(['scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                            str(script), str(original), f'{host}:{args.output_dir}/'],
                           check=True, start_new_session=True)

        with ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(prepare, [HOSTS['202'], HOSTS['203']]))
        for box, host in HOSTS.items():
            worker = args.output_dir / script.name if host else script
            command = command_for(box, worker, args.run_id, args.duration,
                                  args.include_poses and box == '201')
            command += ' --output-dir ' + shlex.quote(str(args.output_dir))
            argv = SSH + [host, 'bash -c ' + shlex.quote(command)] if host else ['bash', '-c', command]
            logs[box] = root / f'box{box}.log'
            with logs[box].open('wb') as output:
                processes[box] = subprocess.Popen(argv, stdin=subprocess.PIPE,
                    stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + 40
        while not all(READY in log.read_text(errors='replace') for log in logs.values()):
            if requested.is_set() or stop.exists():
                print('已取消本轮启动，尚未统一放行；日志保留：', root, flush=True)
                return 0
            if any(p.poll() is not None for p in processes.values()) or time.monotonic() > deadline:
                raise RuntimeError(f'三盒未全部就绪，检查{root}')
            time.sleep(.1)
        if requested.is_set() or stop.exists():
            print('已取消本轮启动，尚未统一放行。', flush=True)
            return 0
        for process in processes.values():
            process.stdin.write(b'GO\n')
            process.stdin.flush()
        print(f'三盒已统一放行，上限{args.duration:g}秒；等待各盒录包进程启动。', flush=True)
        print(f'本轮目录：{root}', flush=True)
        announced = sent = False
        while any(p.poll() is None for p in processes.values()):
            if not announced and all(RECORDING in p.read_text(errors='replace') for p in logs.values()):
                print('三盒录包进程已启动；可以开始本轮遥控测试。', flush=True)
                announced = True
            if not sent and (requested.is_set() or stop.exists()):
                for box, process in processes.items():
                    if process.poll() is None:
                        try:
                            process.stdin.write(b'STOP\n')
                            process.stdin.flush()
                        except BrokenPipeError:
                            print(f'盒{box}控制连接已结束，检查该盒日志。', flush=True)
                print('已发送三盒停止请求，正在保存、压缩和收包；请保持三盒通电及自组网。', flush=True)
                sent = True
            time.sleep(.1)

        def collect(item):
            box, process = item
            if process.wait():
                return f'盒{box}失败，查看{logs[box]}'
            archive = args.output_dir / f'uwb_imu_livox_v{box}_{args.run_id}.tar.gz'
            if HOSTS[box]:
                result = subprocess.run(['scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                                         f'{HOSTS[box]}:{archive}', str(root)])
                if result.returncode:
                    return f'盒{box}回传失败，原包保留在{archive}'
            else:
                archive.rename(root / archive.name)
            print(f'盒{box}压缩包已收齐', flush=True)
            return None

        with ThreadPoolExecutor(max_workers=3) as pool:
            failures = [r for r in pool.map(collect, processes.items()) if r]
        if failures:
            raise RuntimeError('\n'.join(failures))
        print(f'最终压缩包：{pack_results(root)}', flush=True)
        return 0
    finally:
        for process in processes.values():
            process.stdin.close()
        current.unlink()
        signal.signal(signal.SIGINT, previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('-s', '--stop', action='store_true', help='请求停止201当前这轮手动录包')
    group.add_argument('-b', '--box-id', choices=('201', '202', '203'), help=argparse.SUPPRESS)
    parser.add_argument('-d', '--duration', type=float, default=1800,
                        help='最长录制秒数，到时自动保存，默认1800秒；可用-s提前结束')
    parser.add_argument('-p', '--include-poses', action='store_true', help='在201加录身份和定位结果')
    parser.add_argument('-r', '--run-id', default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('-o', '--output-dir', type=Path, default=Path('/home/firefly/sensor_test'))
    args = parser.parse_args()
    args.output_dir = args.output_dir.resolve()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('时长上限须为有限正数')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('本轮编号只能含字母、数字、下划线和横线')
    if args.box_id and args.include_poses and args.box_id != '201':
        parser.error('定位结果只在201录制')
    if args.stop:
        current = args.output_dir / CURRENT
        if not current.is_file():
            print('当前没有运行中的现场手动录包。')
            return 1
        root = Path(current.read_text().strip())
        (root / STOP).touch()
        print(f'已提交停止请求：{root}；在现场录包.log确认保存及最终压缩包。')
        return 0
    if args.box_id:
        return record_box(args)
    return record_three_boxes(args, parser)


if __name__ == '__main__':
    raise SystemExit(main())
