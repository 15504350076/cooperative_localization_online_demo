#!/usr/bin/env python3
"""正式采集前的单盒原始短包检查，不启动驱动、不操作授时。"""
import argparse
from datetime import datetime, timezone
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import re
import signal
import sqlite3
import struct
import subprocess
import time

from record_box_uwb_imu_livox import stop_process
from uwb_transport_20261130 import uwb_env, KEYS


def summarize(root, groups):
    """按数据库写入顺序统计消息Header，原包只读且不排序改写。"""
    streams = {}
    invalid = []
    for group, config in groups.items():
        for filename in sorted((root / group).glob('*.db3')):
            with sqlite3.connect(filename.resolve().as_uri() + '?mode=ro', uri=True) as db:
                for topic, kind, raw in db.execute(
                        'SELECT t.name,t.type,m.data FROM messages m '
                        'JOIN topics t ON t.id=m.topic_id ORDER BY m.id'):
                    if topic not in config['topics']:
                        continue
                    # The supported messages all begin with std_msgs/Header in CDR1.
                    if (kind not in {'sensor_msgs/msg/Imu', 'sensor_msgs/msg/PointCloud2',
                                    'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
                                    'cooperative_interfaces/msg/UwbRange',
                                    'cooperative_interfaces/msg/GnssPosition'}
                            or len(raw) < 12 or raw[:2] not in (b'\x00\x00', b'\x00\x01')):
                        invalid.append(topic)
                        continue
                    sec, nano = struct.unpack_from('<iI' if raw[1] else '>iI', raw, 4)
                    if nano >= 10**9:
                        invalid.append(topic)
                        continue
                    stamp = sec * 10**9 + nano
                    detail = {}
                    key = topic
                    if kind in ('cooperative_interfaces/msg/UwbRange',
                                'cooperative_interfaces/msg/GnssPosition'):
                        from rclpy.serialization import deserialize_message
                        from rosidl_runtime_py.utilities import get_message
                        msg = deserialize_message(raw, get_message(kind))
                        if kind.endswith('/UwbRange'):
                            key += f' | {msg.src_id}->{msg.target_id}'
                        else:
                            key += f' | node_id={msg.node_id}'
                            detail = {'status': msg.status,
                                      'position_finite': all(math.isfinite(v) for v in
                                          (msg.latitude, msg.longitude, msg.altitude))}
                    v = streams.setdefault(key, {'topic': topic, 'type': kind,
                        'count': 0, 'first_ns': stamp, 'last_ns': stamp,
                        'min_ns': stamp, 'max_ns': stamp, 'backward_count': 0,
                        'max_backward_ms': 0, 'repeat_count': 0,
                        'zero_count': 0, 'max_gap_ms': 0})
                    if v['count']:
                        delta = (stamp - v['last_ns']) / 1e6
                        v['backward_count'] += delta < 0
                        v['repeat_count'] += delta == 0
                        v['max_backward_ms'] = max(v['max_backward_ms'], -delta)
                        v['max_gap_ms'] = max(v['max_gap_ms'], delta)
                    v['count'] += 1
                    v['last_ns'] = stamp
                    v['min_ns'] = min(v['min_ns'], stamp)
                    v['max_ns'] = max(v['max_ns'], stamp)
                    v['zero_count'] += stamp == 0
                    if detail:
                        v['last_gnss'] = detail
    return streams, invalid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-b', '--box-id', required=True, choices=['201', '202', '203'])
    parser.add_argument('-d', '--duration', type=float, default=10, help='录包秒数，默认10')
    parser.add_argument('-s', '--sensors', default='uwb,imu,livox,gnss',
                        help='逗号分隔，默认uwb,imu,livox,gnss；只检查需要的传感器')
    parser.add_argument('-c', '--camera', action='store_true', help='加录本盒三路图像，优先选已发布JPEG')
    parser.add_argument('-o', '--output-dir', type=Path, default=Path('/home/firefly/sensor_test'))
    args = parser.parse_args()
    selected = set(args.sensors.split(','))
    if not selected <= {'uwb', 'imu', 'livox', 'gnss'} or not selected:
        parser.error('-s只能选择uwb,imu,livox,gnss，不留空格')
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('-d须为有限正数')
    if args.camera and args.box_id == '203':
        parser.error('203当前未装相机，不加-c')
    addresses = subprocess.run(['hostname', '-I'], text=True, capture_output=True, check=True).stdout
    if not re.search(r'\b192\.168\.(?:1|2)\.' + args.box_id + r'\b', addresses):
        parser.error(f'当前IP为{addresses.strip()}，请在盒{args.box_id}自己的SSH终端执行')

    groups = {}
    shared = (['/uwb/range'] if 'uwb' in selected else []) + (
              ['/gnss/fix'] if 'gnss' in selected else [])
    if shared:
        transport = uwb_env(running=True)
        groups['uwb_gnss'] = {'topics': shared, 'local': transport['ROS_LOCALHOST_ONLY'],
            'rmw': transport['RMW_IMPLEMENTATION'], 'domain': transport['ROS_DOMAIN_ID'],
            'transport': {key: transport[key] for key in KEYS if key in transport}}
    if 'imu' in selected or args.camera:
        groups['imu_camera'] = {'topics': ['/imu/raw'] if 'imu' in selected else [],
                               'local': '1', 'rmw': 'rmw_fastrtps_cpp', 'domain': '0'}
    if 'livox' in selected:
        radar = {'topics': ['/livox/lidar', '/livox/imu'],
                 'local': '0' if args.box_id == '203' else '1',
                 'rmw': 'rmw_fastrtps_cpp' if args.box_id == '203' else 'rmw_cyclonedds_cpp',
                 'domain': '0'}
        found = subprocess.run(['pgrep', '-n', '-f', '/livox_ros_driver2_node( |$)'],
                               text=True, capture_output=True).stdout.strip()
        if found:
            values = dict(x.split('=', 1) for x in Path(f'/proc/{found}/environ').read_text().split('\0') if '=' in x)
            radar['local'] = values.get('ROS_LOCALHOST_ONLY', '0')
            radar['domain'] = values.get('ROS_DOMAIN_ID', '0')
            maps = Path(f'/proc/{found}/maps').read_text()
            for rmw in ['rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp']:
                if '/lib' + rmw + '.so' in maps:
                    radar['rmw'] = rmw
            if 'RMW_IMPLEMENTATION' in values:
                radar['rmw'] = values['RMW_IMPLEMENTATION']
        groups['livox'] = radar

    if args.camera:
        env = dict(os.environ, ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
        found = subprocess.run(['ros2', 'topic', 'list', '--no-daemon', '-t'],
                               env=env, text=True, capture_output=True, check=True).stdout
        for number in [33, 42, 51]:
            base = f'/box{args.box_id}/camera_video{number}/image_nv12'
            topic = base + '/compressed' if re.search(re.escape(base + '/compressed') + r'\s+\[', found) else base
            groups['imu_camera']['topics'].append(topic)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    # UTC label uses this box's current date; no manual round identifier needed.
    stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    root = args.output_dir / f'preflight_box{args.box_id}_{stamp}'
    root.mkdir()
    facts = {'box': args.box_id, 'addresses': addresses.strip(), 'duration_s': args.duration,
             'disk_available_gib': os.statvfs(root).f_bavail * os.statvfs(root).f_frsize / 2**30,
             'groups': groups, 'camera_included': args.camera}
    facts['services'] = subprocess.run(['systemctl', 'show', 'livox', 'v4l2_to_yuv_ros2',
            'gpsd', 'chrony', 'ptp4l', 'phc2sys', 'rtcmd', 'ec20',
            '-p', 'Id', '-p', 'ActiveState', '-p', 'MainPID'], text=True, capture_output=True).stdout
    (root / '检查配置.json').write_text(json.dumps(facts, ensure_ascii=False, indent=2) + '\n')
    print(f'盒{args.box_id}检查目录：{root}\n原始短包录制{args.duration:g}秒；已有驱动保持运行。', flush=True)
    if args.camera:
        print('本轮包含原图或JPEG，文件可能较大；不会改变相机格式或帧率。', flush=True)
    processes, logs = [], []
    interrupted = False
    recording_start = time.monotonic()
    try:
        for name, cfg in groups.items():
            log = (root / f'{name}_record.log').open('wb')
            logs.append(log)
            env = dict(os.environ, ROS_DOMAIN_ID=cfg['domain'], ROS_LOCALHOST_ONLY=cfg['local'],
                       RMW_IMPLEMENTATION=cfg['rmw'])
            if name == 'uwb_gnss':
                for key in KEYS:
                    env.pop(key, None)
                env.update(cfg['transport'])
            processes.append(subprocess.Popen(['ros2', 'bag', 'record', '-s', 'sqlite3',
                    '-o', str(root / name), *cfg['topics']], env=env, stdin=subprocess.DEVNULL,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        time.sleep(args.duration)
    except KeyboardInterrupt:
        interrupted = True
        print('正在结束短包并保存，请等待。', flush=True)
    finally:
        # Reuse the existing, tested process-group stop path; only our recorders are stopped.
        with ThreadPoolExecutor(max_workers=len(groups)) as pool:
            list(pool.map(stop_process, processes))
        for log in logs:
            log.close()
    facts['recording_elapsed_s'] = time.monotonic() - recording_start
    codes = [p.wait() for p in processes]
    streams, invalid = summarize(root, groups)
    expected = [t for c in groups.values() for t in c['topics']]
    missing = [t for t in expected if not any(v['topic'] == t for v in streams.values())]
    unfinished = [g for g in groups if not (root / g / 'metadata.yaml').is_file()]
    warnings = []
    for key, v in streams.items():
        if v['backward_count'] or v['repeat_count'] or v['zero_count']:
            warnings.append(f"{key}：回退{v['backward_count']}、重复{v['repeat_count']}、零时间{v['zero_count']}；保留原包，离线按连续段处理。")
        if v['max_gap_ms'] > facts['recording_elapsed_s'] * 1000:
            warnings.append(f"{key}：Header间隔超过整轮录制时长，检查校时跨段或较早帧。")
        if v.get('last_gnss'):
            fix = v['last_gnss']
            warnings.append(f"{key}：最新状态{fix['status']}，位置有限值={fix['position_finite']}；RTK固定/浮点还需核对原始GGA。")
    start = max((v['min_ns'] for v in streams.values()), default=0)
    end = min((v['max_ns'] for v in streams.values()), default=0)
    overlap = max(0, end-start)/1e9
    if len(streams) > 1 and overlap == 0:
        warnings.append('已收到流没有共同Header区间，正式融合前先核对各时基；原始采集可按本轮安排分开保存。')
    failed = bool(missing or unfinished or invalid or any(c not in (0, -signal.SIGINT, 128+signal.SIGINT) for c in codes))
    conclusion = '有缺项，先按报告排查，再录正式长包。' if failed else '所选话题均已录到；结合下表检查时间和数据质量。'
    result = dict(facts, interrupted=interrupted, return_codes=codes, streams=streams,
                  missing_topics=missing, unfinished_bags=unfinished, invalid_headers=len(invalid),
                  header_range_overlap_s=overlap, warnings=warnings, conclusion=conclusion)
    (root / '检查结果.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    report = [f'盒{args.box_id} 正式采集前短包检查', conclusion, '',
              '话题/有向测距边 | 消息数 | 首末Header(秒) | 回退次数/最大毫秒 | 重复 | 最大前向间隔毫秒']
    for key, v in streams.items():
        report.append(f"{key} | {v['count']} | {v['first_ns']/1e9:.9f}～{v['last_ns']/1e9:.9f} | {v['backward_count']}/{v['max_backward_ms']:.3f} | {v['repeat_count']} | {v['max_gap_ms']:.3f}")
    report += ['', '缺少消息的话题：' + (', '.join(missing) or '无'),
               '未正常保存的bag：' + (', '.join(unfinished) or '无'),
               f'已收到流的Header范围交集：{overlap:.6f}秒。该数值按首末范围计算；如有校时跳变，先排除跳变段，不能把交集当作同步精度。',
               '相机消息数稀疏、最大间隔大时检查相应镜头；201小点云包数量不能当完整扫描帧率。',
               '共享UWB按有向边统计，不将不同发布者交错当成单个时钟回退；无publisher身份字段时同一有向边仍可能包含多个来源，必要时离线进一步核对。',
               'GNSS有效位置和RTK条件单独评价；少量异常段可以离线处理，程序不设定位精度或毫秒同步验收指标。',
               '驱动未运行时按21号启动；有进程但消息为0时，检查录包日志、话题和通信环境，不重复启动第二份驱动。',
               '本脚本不启动相机/传感器、不改时间或服务、不删除旧数据，结果只反映本盒这一短窗。'] + warnings
    (root / '检查结果.txt').write_text('\n'.join(report) + '\n')
    print(conclusion + f'\n先看：{root}/检查结果.txt\n原始短包和JSON均保留，无需等待另一次分析。', flush=True)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
