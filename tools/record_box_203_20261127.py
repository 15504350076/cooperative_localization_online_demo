#!/usr/bin/env python3
"""203盒录UWB、车载IMU和Livox；适用于本轮已确认的域0、Fast DDS环境。

UWB和Livox使用ROS_LOCALHOST_ONLY=0，车载IMU使用1。
复用同目录原完整脚本的停止逻辑；不启停驱动，不修改授时或消息内容。
本入口只用于203，旧单盒和三盒入口保持原样。
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import tarfile
import time

from record_box_uwb_imu_livox import livox_rmw, stop_process


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-b', '--box-id', choices=('203',), default='203')
    parser.add_argument('-d', '--duration', type=float, default=10)
    parser.add_argument('-r', '--run-id', default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('-o', '--output-dir', type=Path, default=Path('/home/firefly/sensor_test'))
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('录制时长须为有限正数')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('本轮编号只能含字母、数字、下划线和横线')
    if livox_rmw() is None:
        return 2

    root = args.output_dir / f'uwb_imu_livox_v203_{args.run_id}'
    root.mkdir(parents=True, exist_ok=False)
    streams = {
        'uwb': ('0', ['/uwb/range']),
        'imu': ('1', ['/imu/raw']),
        'livox': ('0', ['/livox/lidar', '/livox/imu']),
    }
    (root / '录制内容.json').write_text(json.dumps({
        'box_id': args.box_id, 'duration_s': args.duration,
        'topics': {name: topics for name, (_, topics) in streams.items()},
        'ROS_DOMAIN_ID': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
        'ROS_LOCALHOST_ONLY': {name: local for name, (local, _) in streams.items()},
    }, ensure_ascii=False, indent=2) + '\n')

    processes = []
    logs = []
    try:
        for name, (localhost, topics) in streams.items():
            log = (root / f'{name}_record.log').open('wb')
            logs.append(log)
            processes.append(subprocess.Popen(
                ['ros2', 'bag', 'record', '-o', str(root / name), *topics],
                env=dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY=localhost,
                         RMW_IMPLEMENTATION='rmw_fastrtps_cpp'),
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True))
        print(f'盒203三路录包已启动，录制{args.duration:g}秒；目录：{root}', flush=True)
        time.sleep(args.duration)
    except KeyboardInterrupt:
        print('收到Ctrl+C，正在停止并保存三个bag。', flush=True)
    finally:
        with ThreadPoolExecutor(max_workers=3) as pool:
            list(pool.map(stop_process, processes))
        codes = [process.wait() for process in processes]
        for log in logs:
            log.close()

    if any(code not in (0, -signal.SIGINT, 128 + signal.SIGINT) for code in codes):
        print(f'录包进程异常退出：{dict(zip(streams, codes))}；保留日志和数据：{root}')
        return 1
    failures = []
    for name, (_, topics) in streams.items():
        bag = root / name
        counts = dict.fromkeys(topics, 0)
        for database in bag.glob('*.db3'):
            with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as db:
                for topic, count in db.execute(
                        'SELECT t.name, COUNT(m.id) FROM topics t LEFT JOIN messages m '
                        'ON m.topic_id=t.id GROUP BY t.id'):
                    if topic in counts:
                        counts[topic] += count
        print(f'{name}消息数：{counts}', flush=True)
        if not (bag / 'metadata.yaml').is_file() or any(count == 0 for count in counts.values()):
            failures.append(name)
    if failures:
        print(f'录包未完成或存在空话题：{failures}；未生成压缩包，原文件保留：{root}')
        return 1

    archive = root.with_suffix('.tar.gz')
    print(f'正在压缩：{archive}', flush=True)
    with tarfile.open(archive, 'w:gz', compresslevel=1) as tar:
        tar.add(root, arcname=root.name)
    print(f'本盒压缩包：{archive}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
