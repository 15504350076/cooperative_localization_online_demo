#!/usr/bin/env python3
"""在201读取三盒最近一轮录包报告，核对本机三种传感器的共同Header时长。"""

import json
from pathlib import Path
import shlex
import subprocess


READ = '''import json, pathlib, re
base = pathlib.Path('/home/firefly/sensor_test')
box = BOX
session = pathlib.Path((base / f'formal_box{box}_最近.txt').read_text().strip())
assert (session / '保存结束.json').is_file(), f'盒{box}尚未保存完成'
log = (session / 'record.log').read_text(errors='replace')
data = pathlib.Path(re.search(r'盒(?:201|202|203)检查目录：([^\\n]+)', log)[1])
report = json.loads((data / '检查结果.json').read_text())
print(json.dumps({'box': box, 'data': str(data), 'report': report}, ensure_ascii=False))'''


def main():
    records = []
    for box in (201, 202, 203):
        code = READ.replace('BOX', str(box))
        command = ['python3', '-c', code] if box == 201 else [
            'ssh', '-T', '-o', 'ConnectTimeout=8', '-o', 'PreferredAuthentications=password',
            '-o', 'PubkeyAuthentication=no', f'firefly@192.168.2.{box}',
            'python3 -c ' + shlex.quote(code)]
        result = subprocess.run(command, text=True, capture_output=True)
        if result.returncode:
            print(f'【有问题】盒{box}报告读取失败：{result.stderr.strip() or result.stdout.strip()}')
            return 1
        records.append(json.loads(result.stdout))

    first, last = [], []
    problems = []
    for record in records:
        box = record['box']
        report = record['report']
        node = box - 200
        expected = [f'/uwb/range | {node}->{other}' for other in (1, 2, 3) if other != node]
        expected += [f'/gnss/fix | node_id={node}', '/imu/raw']
        print(f'盒{box}：{record["data"]}')
        for name in expected:
            stream = report['streams'].get(name)
            if not stream or not stream['count']:
                problems.append(f'盒{box}缺少{name}')
                continue
            first.append(stream['min_ns'])
            last.append(stream['max_ns'])
            if stream['backward_count'] or stream['zero_count']:
                problems.append(f'盒{box} {name}有回退或零时间')
            print(f'  {name}：{stream["count"]}条，最大间隔{stream["max_gap_ms"] / 1000:.3f}秒')
        if report['unfinished_bags']:
            problems.append(f'盒{box}录包尚未完整保存')

    common = max(0, min(last) - max(first)) / 1e9 if first and last else 0
    print(f'三盒本机UWB、GNSS、车载IMU的共同Header范围：{common:.3f}秒（{common / 60:.2f}分钟）')
    for issue in problems:
        print('  ' + issue)
    if common >= 1800 and not problems:
        print('【达到30分钟共同消息头范围】')
        return 0
    print('【未达到30分钟共同消息头范围或数据有问题】保留原包，按上方结果核对。')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
