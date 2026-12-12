#!/usr/bin/env python3
"""201的/opt部署版三路相机短测：单进程三路Image及车载IMU同包。

只启停本次创建的相机和录包进程，不启动或修改UWB、IMU、雷达及授时服务。
设备号采用本轮已查到的video33、video42、video51，不代表已确认镜头朝向。
"""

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
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu

from record_box_uwb_imu_livox import stop_process


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--program', type=Path, default=Path(
        '/opt/v4l2_yuv_ros2_clean/Install/Bin/v4l2_to_yuv_ros2'))
    parser.add_argument('-d', '--duration', type=float, default=5)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('-r', '--run-id', default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    parser.add_argument('-o', '--output-dir', type=Path, default=Path('/home/firefly/sensor_test'))
    args = parser.parse_args()
    if not args.program.is_file() or not os.access(args.program, os.X_OK):
        parser.error('未找到可执行相机程序，请先完成本轮盒端编译')
    if not math.isfinite(args.duration) or args.duration <= 0 or min(args.width, args.height, args.fps) <= 0:
        parser.error('时长、宽高和请求帧率须为正数，时长须有限')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.run_id):
        parser.error('本轮编号只能含字母、数字、下划线和横线')
    devices = ('video33', 'video42', 'video51')
    if subprocess.run(['fuser', *('/dev/'+name for name in devices)], capture_output=True).returncode == 0:
        parser.error('相机设备已有进程占用，先核对已有采集，不重复启动')
    root = args.output_dir / f'camera_opt_box201_{args.run_id}'
    root.mkdir(parents=True, exist_ok=False)
    topics = {name: f'/box201/camera_{name}/image_nv12' for name in devices}
    seen = dict.fromkeys(devices, 0)
    os.environ.update(ROS_DOMAIN_ID='0', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    rclpy.init()
    node = rclpy.create_node('camera201_short_check')

    def on_image(name, message):
        seen[name] += 1

    subscriptions = [node.create_subscription(
        Image, topic, lambda message, name=name: on_image(name, message), qos_profile_sensor_data)
        for name, topic in topics.items()]
    processes = []
    logs = []
    recorder = None
    try:
        log = (root / 'camera_opt.log').open('wb')
        logs.append(log)
        command = [str(args.program)]
        for name, topic in topics.items():
            command.extend(['/dev/'+name, topic, str(args.width), str(args.height), str(args.fps)])
        processes.append(subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True))
        deadline = time.monotonic()+12
        while not all(seen.values()) and time.monotonic() < deadline and all(p.poll() is None for p in processes):
            rclpy.spin_once(node, timeout_sec=.1)
        if not all(seen.values()):
            print(f'三路未全部收到Image：{seen}；继续保存可用路，缺路会标为0。', flush=True)
        log = (root / 'image_record.log').open('wb')
        logs.append(log)
        recorder = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', str(root/'bag'), *topics.values(), '/imu/raw'],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        print(f'开始录已请求的三路Image及车载IMU，时长{args.duration:g}秒：{root}', flush=True)
        deadline = time.monotonic()+args.duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        stop_process(recorder)
        if recorder is not None:
            recorder.wait()
        for process in processes:
            stop_process(process)
            process.wait()
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()

    result = {'device': '201', 'program': str(args.program), 'camera_processes': 1, 'requested': {'width': args.width, 'height': args.height,
              'fps': args.fps, 'duration_s': args.duration}, 'topics': {}}
    classes = {**{topic: Image for topic in topics.values()}, '/imu/raw': Imu}
    with sqlite3.connect((root/'bag/bag_0.db3').resolve().as_uri()+'?mode=ro', uri=True) as db:
        for topic, message_class in classes.items():
            rows = db.execute('SELECT m.id,m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
                              'WHERE t.name=? ORDER BY m.id', (topic,)).fetchall()
            item = {'count': len(rows)}
            if rows:
                first = deserialize_message(rows[0][1], message_class)
                last = deserialize_message(rows[-1][1], message_class)
                item.update(first_header_ns=first.header.stamp.sec*10**9+first.header.stamp.nanosec,
                            last_header_ns=last.header.stamp.sec*10**9+last.header.stamp.nanosec,
                            frame_id=first.header.frame_id)
                if message_class is Image:
                    name = next(name for name, value in topics.items() if value == topic)
                    (root/f'{name}.nv12').write_bytes(bytes(first.data))
                    item.update(width=first.width, height=first.height, step=first.step,
                                encoding=first.encoding, data_bytes=len(first.data), first_message_id=rows[0][0])
            result['topics'][topic] = item
    (root/'检查结果.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    print(f'三路相机和本次录包均已停止，原传感器服务保持运行。结果：{root}', flush=True)
    return 0 if recorder.returncode in (0, -signal.SIGINT, 128+signal.SIGINT) and all(
        item['count'] > 0 for item in result['topics'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
