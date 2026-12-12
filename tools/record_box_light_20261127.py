#!/usr/bin/env python3
"""只录车载IMU，或录UWB和车载IMU；20261127版子进程不读取终端，Ctrl+C由主程序处理。"""

import argparse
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-b', '--box-id', choices=('201', '202', '203'), required=True)
    parser.add_argument('-m', '--mode', choices=('imu', 'uwb-imu'), default='uwb-imu')
    parser.add_argument('-d', '--duration', type=float, default=60, help='录制秒数，默认60')
    parser.add_argument('-r', '--run-id', default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('-o', '--output-dir', type=Path, default=Path('/home/firefly/sensor_test'))
    parser.add_argument('-p', '--include-poses', action='store_true',
                        help='仅201的uwb-imu模式：加录身份及默认融合位置')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('录制时长须为有限正数')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('本轮编号只能含字母、数字、下划线和横线')
    if args.include_poses and (args.box_id != '201' or args.mode != 'uwb-imu'):
        parser.error('--include-poses仅用于201的uwb-imu模式')

    root = args.output_dir / f"{args.mode.replace('-', '_')}_v{args.box_id}_{args.run_id}"
    root.mkdir(parents=True, exist_ok=False)
    streams = {'imu': ('1', ['/imu/raw'])}
    if args.mode == 'uwb-imu':
        streams['uwb'] = ('0', ['/uwb/range'] + (
            ['/node/id', '/cooperative_localization/poses_2d'] if args.include_poses else []))
    (root / '录制内容.json').write_text(json.dumps({
        'box_id': args.box_id, 'mode': args.mode, 'duration_s': args.duration,
        'topics': {name: topics for name, (_, topics) in streams.items()},
        'ROS_DOMAIN_ID': '0', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
        'ROS_LOCALHOST_ONLY': {name: local for name, (local, _) in streams.items()},
    }, ensure_ascii=False, indent=2) + '\n')

    processes = []
    logs = []
    interrupted = False
    try:
        for name, (localhost, topics) in streams.items():
            environment = dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY=localhost,
                               RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            log = (root / f'{name}_record.log').open('wb')
            logs.append(log)
            # Ubuntu自带timeout按Ctrl+C方式结束record，另给10秒保存退出。
            processes.append(subprocess.Popen(
                ['timeout', '-s', 'INT', '-k', '10s', f'{args.duration:g}s',
                 'ros2', 'bag', 'record', '-o', str(root / name), *topics],
                env=environment, stdin=subprocess.DEVNULL, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True))
        print(f'盒{args.box_id}：{args.mode}，录制{args.duration:g}秒；目录：{root}', flush=True)
        codes = [process.wait() for process in processes]
    except KeyboardInterrupt:
        interrupted = True
        print('收到Ctrl+C，正在保存本盒录包。', flush=True)
    finally:
        for process in processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in processes:
            process.wait()
        for log in logs:
            log.close()

    # timeout正常到时返回124；强制结束或record报错不当作成功。
    if not interrupted and any(code not in (0, 124) for code in codes):
        print(f'录包进程异常退出：{codes}，检查{root}中的日志。')
        return 1
    failures = []
    for name, (_, topics) in streams.items():
        bag = root / name
        databases = list(bag.glob('*.db3'))
        counts = dict.fromkeys(topics, 0)
        for database in databases:
            with sqlite3.connect(database.resolve().as_uri() + '?mode=ro', uri=True) as db:
                for topic, count in db.execute(
                        'SELECT t.name, COUNT(m.id) FROM topics t LEFT JOIN messages m '
                        'ON m.topic_id=t.id GROUP BY t.id'):
                    if topic in counts:
                        counts[topic] += count
        print(f'{name}消息数：{counts}')
        if not (bag / 'metadata.yaml').is_file() or any(count == 0 for count in counts.values()):
            failures.append(name)
    if failures:
        print(f'录包未完成或存在空话题：{failures}；原文件保留：{root}')
        return 1
    archive = root.with_suffix('.tar.gz')
    with tarfile.open(archive, 'w:gz', compresslevel=1) as tar:
        tar.add(root, arcname=root.name)
    print(f'本盒压缩包：{archive}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
