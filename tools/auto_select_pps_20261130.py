#!/usr/bin/env python3
"""采集前检查本机新GNSS数据；有效选0、确认无有效定位选1；仅执行一次。"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from uwb_transport_20261130 import uwb_env

CONFIG = Path('/home/firefly/imu_ws/install/gnss_uwb/share/gnss_uwb/config/params.yaml')
LOG = Path('/home/firefly/sensor_test/启动日志/gnss_uwb.log')
OUTPUT = Path('/home/firefly/sensor_test')
LEAF = '/gnss_uwb( |$)'


def valid_rmc(line, include_invalid=False):
    """只接受本机GNSS日志中的完整、校验正确且UTC有效的RMC。"""
    found = re.search(r'Received GNSS line:\s*(\$[A-Z]{2}RMC,[^*\r\n]+\*[0-9A-Fa-f]{2})', line)
    if not found:
        return None
    sentence = found[1]
    payload, checksum = sentence[1:].split('*')
    if not payload.isascii():
        return None
    value = 0
    for char in payload.encode('ascii'):
        value ^= char
    fields = payload.split(',')
    if value != int(checksum, 16) or len(fields) < 10:
        return None
    if include_invalid and fields[2] == 'V':
        return {'sentence': sentence, 'utc': None, 'valid': False}
    if fields[2] != 'A':
        return None
    clock = fields[1].split('.')[0]
    if not re.fullmatch(r'\d{6}', clock) or not re.fullmatch(r'\d{6}', fields[9]):
        return None
    try:
        utc = datetime.strptime(fields[9] + clock, '%d%m%y%H%M%S').replace(tzinfo=timezone.utc)
    except ValueError:
        return None
    return {'sentence': sentence, 'utc': utc.isoformat(), 'valid': True}


def wait_for_fix(box, end):
    """新版没有原句日志，限时订阅本机GNSS；消息Header不充当原句UTC。"""
    import yaml  # ROS2 CLI已有依赖。
    remaining = end - time.monotonic()
    if remaining <= 0:
        return None
    env = uwb_env(running=True)
    query = subprocess.run(['timeout', '-s', 'INT', '-k', '3s', f'{remaining:.3f}s',
        'ros2', 'topic', 'echo', '--no-daemon', '--qos-profile', 'sensor_data',
        '/gnss/fix', 'cooperative_interfaces/msg/GnssPosition',
        '--filter', f'm.node_id == {int(box)-200}'],
        env=env, text=True, capture_output=True)
    if not query.stdout.strip():
        return None
    try:
        messages = list(yaml.safe_load_all(query.stdout))
    except yaml.YAMLError:
        print('GNSS订阅未取得完整消息，保持原参数。')
        return None
    invalid = None
    for msg in messages:
        if not isinstance(msg, dict) or msg.get('node_id') != int(box)-200:
            continue
        status = msg.get('status')
        if status == -1:
            invalid = {'sentence': None, 'utc': None, 'valid': False,
                       'source': 'ROS本机GNSS明确无有效定位', 'node_id': msg['node_id'], 'status': status}
        elif isinstance(status, int) and status >= 0 and all(
                math.isfinite(msg.get(k, float('nan'))) for k in ('latitude', 'longitude', 'altitude')):
            stamp = msg['header']['stamp']
            return {'sentence': None, 'utc': None, 'valid': True, 'source': 'ROS本机有效GNSS定位',
                    'node_id': msg['node_id'], 'status': status,
                    'header_ns': stamp['sec'] * 10**9 + stamp['nanosec'],
                    'query_exit_code': query.returncode}
    return invalid


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-b', '--box-id', choices=['201', '202', '203'], help='可省略，按本机IP识别')
    parser.add_argument('-d', '--duration', type=float, default=10, help='等待节点就绪及本机新GNSS数据的总秒数，默认10')
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('-d须为有限正数')
    addresses = subprocess.run(['hostname', '-I'], text=True, capture_output=True, check=True).stdout
    boxes = set(re.findall(r'\b192\.168\.(?:1|2)\.(20[123])\b', addresses))
    if len(boxes) != 1 or (args.box_id and args.box_id not in boxes):
        parser.error(f'无法确认本盒或盒号不符：{addresses.strip()}')
    box = next(iter(boxes))
    recording = subprocess.run(['pgrep', '-af', '[r]os2 bag record|[p]reflight_box_sensors_20261130[.]py'],
                               text=True, capture_output=True)
    if recording.returncode == 0:
        print('本盒仍有录包，未检查或修改时间源。先正常停包，再执行本命令。')
        return 1
    original = CONFIG.read_text()
    matches = list(re.finditer(r'(?m)^([ \t]*pps_source:[ \t]*)([01])([ \t]*(?:#.*)?)$', original))
    if len(matches) != 1:
        parser.error('实际安装配置须只有一项pps_source，且值为0或1')
    match = matches[0]
    mode = int(match[2])
    end = time.monotonic() + args.duration
    while True:
        running = subprocess.run(['pgrep', '-f', LEAF], text=True, capture_output=True)
        if running.returncode == 0 and LOG.is_file():
            break
        if time.monotonic() >= end:
            print('等待窗口内UWB/GNSS仍未就绪；检查启动日志后再试。未改配置。')
            return 1
        time.sleep(0.1)

    nodes = running.stdout.split()
    if len(nodes) != 1:
        print('本机UWB/GNSS节点不唯一，未改配置；先核对现有进程。')
        return 1
    has_raw_log = b'Received GNSS line:' in Path(f'/proc/{nodes[0]}/exe').read_bytes()
    print(f'盒{box}：pps_source={mode}，最多观察{args.duration:g}秒本机新GNSS数据。', flush=True)
    sample = None
    if not has_raw_log:
        sample = wait_for_fix(box, end)
    else:
        with LOG.open(errors='replace') as stream:
            stream.seek(0, os.SEEK_END)  # 旧日志、其他盒ROS消息均不作为本次有信号的依据。
            while time.monotonic() < end:
                line = stream.readline()
                if line:
                    observed = valid_rmc(line, include_invalid=True)
                    if observed is not None:
                        sample = observed
                        if sample['valid']:
                            break
                else:
                    time.sleep(0.1)

    result = {'box': box, 'previous': mode, 'current': mode, 'gnss': sample, 'changed': False}
    code = 0
    target = (0 if sample.get('valid', True) else 1) if sample is not None else mode
    if sample is None:
        result['message'] = f'【需人工确认】本窗没有可判定的本机新GNSS消息，保持pps_source={mode}；不能把通信未收到当成无GNSS信号。'
        code = 1
    elif mode == target:
        result['message'] = f'【正常】本机GNSS' + ('有效' if target == 0 else '明确无有效定位') + f'，pps_source已为{target}，无需修改或重启。'
    else:
        launch = subprocess.run(['pgrep', '-f', '[r]os2 launch gnss_uwb gnss_uwb_launch[.]py([[:space:]]|$)'],
                                text=True, capture_output=True).stdout.split()
        nodes = running.stdout.split()
        if len(launch) != 1 or len(nodes) != 1:
            result['message'] = '未找到唯一的原UWB/GNSS节点与launch进程，未改配置；请按34号核对启动方式。'
            code = 1
        else:
            suffix = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
            backup = CONFIG.with_name(CONFIG.name + '.before_auto_pps0_' + suffix)
            backup.write_text(original)
            CONFIG.write_text(original[:match.start(2)] + str(target) + original[match.end(2):])
            # nohup后台launch可能忽略SIGINT；直接通知注册了SIGINT处理的节点正常退出。
            restart_env = uwb_env(running=True)
            os.kill(int(nodes[0]), signal.SIGINT)
            for _ in range(20):
                if subprocess.run(['pgrep', '-f', LEAF], capture_output=True).returncode != 0:
                    break
                time.sleep(0.5)
            else:
                CONFIG.write_text(original)
                result['message'] = '旧节点未正常退出，已恢复原配置；未启动第二份驱动。'
                code = 1
            if code == 0:
                env = restart_env
                with LOG.open('ab') as output:
                    proc = subprocess.Popen(['bash', '-c',
                        'source /opt/ros/humble/setup.bash && source /home/firefly/imu_ws/install/setup.bash '
                        '&& exec ros2 launch gnss_uwb gnss_uwb_launch.py'], env=env,
                        stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                        start_new_session=True)
                    time.sleep(2)
                    result.update(current=target, changed=True, backup=str(backup), launch_pid=proc.pid)
                    if proc.poll() is not None:
                        result['message'] = f'【有问题】配置已为{target}，但新launch提前退出；查看gnss_uwb.log，先不要正式录制。'
                        code = 1
                    else:
                        result['message'] = f'【需人工确认】已备份并切到{target}，已提交UWB/GNSS重新启动；按34号等校时稳定并检查逐流Header。'
    OUTPUT.mkdir(parents=True, exist_ok=True)
    report = OUTPUT / f'pps_auto_box{box}_{time.time_ns()}.json'
    report.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(result['message'] + '\n记录：' + str(report))
    print('本命令只判断一次，不在后台监视；只在本次准备阶段选源，录包中不切换；不启停chrony/PTP或其他传感器。')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
