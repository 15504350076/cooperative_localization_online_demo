#!/usr/bin/env python3
"""将12月10日三盒原始IMU增量和UWB Header按时间排列，供现有RTE离线入口回放。"""
import argparse
import csv
import subprocess
from pathlib import Path

from evaluate_rte import HEADER, read_ros_bag

ROOT = Path(__file__).resolve().parents[1]
BOXES = {
    1: 'preflight_box201_20261210_072109_866815',
    2: 'preflight_box202_20261210_072117_693000',
    3: 'preflight_box203_20261210_072120_291329',
}


def imu_rows(box):
    bag = ROOT / 'data' / BOXES[box] / 'imu_camera'
    bucket = None
    sums = [0.0] * 6
    count = 0
    last_t = 0
    for t, _, v in read_ros_bag(bag, '/imu/raw'):
        current = t // 10_000_000
        if bucket is not None and current != bucket:
            yield ('I', last_t, box, 0, *(x / count for x in sums), 0, 0, 0, 0)
            sums = [0.0] * 6
            count = 0
        bucket = current
        last_t = t
        # 10ms窗均值，设备FRD转算法FLU；只用角速度、比力，不使用消息中的姿态。
        for i, value in enumerate((v[0], -v[1], -v[2], v[3], -v[4], -v[5])):
            sums[i] += value
        count += 1
    if count:
        yield ('I', last_t, box, 0, *(x / count for x in sums), 0, 0, 0, 0)


def range_rows():
    bag = ROOT / 'data' / BOXES[1] / 'uwb_gnss'
    for t, _, (src, target, distance) in read_ros_bag(bag, '/uwb/range'):
        if (src, target) in ((1, 2), (1, 3), (2, 3)) and distance > 0:
            yield ('R', t, src, target, distance, 0.1, 0, 0, 0, 0, 0, 0, 0, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--minutes', type=float, default=20,
                        help='从三盒最晚的首个IMU Header起取多少分钟；0为全程')
    parser.add_argument('--output', type=Path,
                        default=ROOT / 'data/analysis_20261210/rte_imu_uwb_input.csv')
    args = parser.parse_args()
    starts = []
    for box in BOXES:
        starts.append(next(imu_rows(box))[1])
    start = max(starts)
    end = start + int(args.minutes * 60e9) if args.minutes else None
    counts = {'I': 0, 'R': 0}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    raw = args.output.with_suffix('.unsorted.csv')
    with raw.open('w', newline='') as f:
        writer = csv.writer(f)
        for stream in [*(imu_rows(box) for box in BOXES), range_rows()]:
            for row in stream:
                t = row[1]
                if t < start:
                    continue
                if end and t > end:
                    break
                writer.writerow(row)
                counts[row[0]] += 1
    with args.output.open('w', newline='') as output:
        output.write(','.join(HEADER) + '\n')
        output.flush()
        with raw.open() as source:
            subprocess.run(['sort', '-S', '1G', '-t,', '-k2,2n', '-k1,1', '-k3,3n', '-k4,4n'],
                           stdin=source, stdout=output, check=True)
    raw.unlink()
    print(f'输入：{args.output}; 起点Header={start}; 时长={args.minutes or "全程"}分钟; {counts}', flush=True)


if __name__ == '__main__':
    main()
