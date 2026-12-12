#!/usr/bin/env python3
"""在201选择三盒录包方式：uwb-imu（默认）、imu、full（调用原完整程序）。

当前网络：电脑连接201，201经192.168.2.202/203免交互SSH控制另外两盒。
精简模式不要求Livox工作空间，不操作传感器驱动、时间戳或授时服务。
原record_three_boxes.py及record_box_uwb_imu_livox.py保持不变。
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

from record_three_boxes import HOSTS, SSH, READY, pack_results


def command_for(box, worker, run_id, duration, mode, include_poses=False):
    arguments = ['python3', '-u', str(worker), '-b', box, '-m', mode,
                 '-r', run_id, '-d', str(duration)]
    environment = ''
    if include_poses:
        arguments.append('-p')
        environment = 'source /home/firefly/zju_coop_ws/install/ros2-box/setup.bash\n'
    return ('set -e\nsource /opt/ros/humble/setup.bash\n'
            'source /home/firefly/imu_ws/install/setup.bash\n' + environment +
            f"printf '{READY}\\n'\n" +
            'read -r -t 60 trigger\n[ "$trigger" = GO ]\nexec ' + shlex.join(arguments))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-m', '--mode', choices=('uwb-imu', 'imu', 'full'), default='uwb-imu')
    parser.add_argument('-d', '--duration', type=float, default=60, help='录制秒数，默认60')
    parser.add_argument('-r', '--run-id', default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('-p', '--include-poses', action='store_true',
                        help='在201加录身份及默认融合位置；imu模式不可用')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('录制时长须为有限正数')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('本轮编号只能含字母、数字、下划线和横线')
    if args.include_poses and args.mode == 'imu':
        parser.error('imu模式只录车载IMU；需要融合位置请用uwb-imu或full')
    if args.mode == 'full':
        original = Path(__file__).resolve().with_name('record_three_boxes.py')
        arguments = [sys.executable, str(original), '--duration', str(args.duration),
                     '--run-id', args.run_id] + (['--include-poses'] if args.include_poses else [])
        print('选择完整录包，调用原record_three_boxes.py。', flush=True)
        os.execv(sys.executable, arguments)

    worker = Path(__file__).resolve().with_name('record_box_light_20261107.py')
    if not worker.is_file():
        parser.error('请将record_box_light_20261107.py放在本脚本同一目录')
    remote_worker = f'/home/firefly/sensor_test/{worker.name}'
    root = Path('/home/firefly/sensor_test') / f"three_boxes_{args.mode.replace('-', '_')}_{args.run_id}"
    root.mkdir(parents=True, exist_ok=False)

    def prepare(host):
        subprocess.run(SSH + [host, 'mkdir -p /home/firefly/sensor_test'], check=True)
        subprocess.run(['scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                        str(worker), f'{host}:{remote_worker}'], check=True)

    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(prepare, [HOSTS['202'], HOSTS['203']]))
    processes = {}
    logs = {}
    try:
        for box, host in HOSTS.items():
            logs[box] = root / f'box{box}.log'
            command = command_for(box, remote_worker if host else worker, args.run_id,
                                  args.duration, args.mode, args.include_poses and box == '201')
            argv = SSH + [host, 'bash -c ' + shlex.quote(command)] if host else ['bash', '-c', command]
            with logs[box].open('wb') as output:
                processes[box] = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=output,
                                                   stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 40
        while not all(READY in log.read_text(errors='replace') for log in logs.values()):
            if any(p.poll() is not None for p in processes.values()) or time.monotonic() > deadline:
                raise RuntimeError(f'三盒环境未全部就绪，检查日志：{root}')
            time.sleep(0.1)
        for process in processes.values():
            process.stdin.write(b'GO\n')
            process.stdin.flush()
        print(f'三盒统一放行：{args.mode}，{args.duration:g}秒；前20秒保持静止。', flush=True)
        print(f'日志：{root}；请等待最终压缩包。', flush=True)

        def collect(item):
            box, process = item
            if process.wait():
                return f'盒{box}失败，检查{logs[box]}'
            filename = f"{args.mode.replace('-', '_')}_v{box}_{args.run_id}.tar.gz"
            archive = Path('/home/firefly/sensor_test') / filename
            if HOSTS[box]:
                result = subprocess.run(['scp', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                                         f'{HOSTS[box]}:{archive}', str(root)])
                if result.returncode:
                    return f'盒{box}回传失败，原文件保留在该盒{archive}'
            else:
                archive.rename(root / filename)
            print(f'盒{box}压缩包已收齐', flush=True)
            return None

        with ThreadPoolExecutor(max_workers=3) as pool:
            failures = [result for result in pool.map(collect, processes.items()) if result]
        if failures:
            raise RuntimeError('\n'.join(failures))
        print(f'最终压缩包：{pack_results(root)}', flush=True)
        print('录制完成；消息头是否回退需下载后逐帧检查。')
    finally:
        # 与原总控一致：放行后各盒按时长自行结束并保存。
        for process in processes.values():
            if process.stdin:
                process.stdin.close()


if __name__ == '__main__':
    main()
