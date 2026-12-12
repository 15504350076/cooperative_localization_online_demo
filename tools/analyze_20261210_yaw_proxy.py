#!/usr/bin/env python3
"""离线积分原始陀螺z轴，并与GNSS计算的行进方向对照；不把行进方向当车体真值。"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from evaluate_rte import read_ros_bag

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'data/analysis_20261210'
START = json.loads((OUT / '总览统计.json').read_text())['common_header_start_ns'] / 1e9
BOXES = {201: '072109_866815', 202: '072117_693000', 203: '072120_291329'}


def angle(x):
    return np.arctan2(np.sin(x), np.cos(x))


def main():
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    results = {}
    tracks = {}
    yaw_series = {}
    for ax, (box, suffix) in zip(axes, BOXES.items()):
        bag = ROOT / f'data/preflight_box{box}_20261210_{suffix}/imu_camera'
        sums, counts = {}, {}
        for stamp, _, values in read_ros_bag(bag, '/imu/raw'):
            sec = int(stamp // 1_000_000_000 - START)
            sums[sec] = sums.get(sec, 0.0) - values[2]  # FRD -> FLU，z轴取反
            counts[sec] = counts.get(sec, 0) + 1
        t = np.array(sorted(sums))
        omega = np.array([sums[s] / counts[s] for s in t])
        # 起始静止段估计z轴常值偏置，只用于扣除陀螺零位。
        bias = float(np.median(omega[(t >= 30) & (t < 480)]))
        gyro_yaw = np.cumsum((omega - bias) * np.r_[0, np.diff(t)])

        track = np.loadtxt(OUT / f'盒{box}_GNSS轨迹.csv', delimiter=',', skiprows=1,
                           encoding='utf-8-sig')
        tracks[box] = track
        g_t = track[:, 0] * 60
        east = np.interp(t, g_t, track[:, 1])
        north = np.interp(t, g_t, track[:, 2])
        dt = 5
        d_e = np.interp(t + dt, t, east) - np.interp(t - dt, t, east)
        d_n = np.interp(t + dt, t, north) - np.interp(t - dt, t, north)
        speed = np.hypot(d_e, d_n) / (2 * dt)
        course = np.arctan2(d_n, d_e)
        valid = (speed >= .7) & (t >= 600) & (t <= t[-1] - dt)
        anchor = np.flatnonzero(valid & (t < 900))[:30]
        if len(anchor) < 10:
            raise ValueError(f'盒{box}机动起始阶段不足10个有效行进方向样本')
        offset = float(np.angle(np.mean(np.exp(1j * angle(course[anchor] - gyro_yaw[anchor])))))
        yaw = angle(gyro_yaw + offset)
        yaw_series[box] = (t, yaw, int(t[anchor[0]]))
        difference = np.abs(np.degrees(angle(yaw[valid] - course[valid])))
        results[str(box)] = {
            'raw_imu_count': int(sum(counts.values())), 'gyro_bias_z_rad_s': bias,
            'anchor_seconds_from_common_start': [int(t[anchor[0]]), int(t[anchor[-1]])],
            'moving_comparison_seconds': int(valid.sum()),
            'gyro_vs_course_absolute_difference_median_deg': float(np.median(difference)),
            'gyro_vs_course_absolute_difference_p95_deg': float(np.percentile(difference, 95)),
            'gyro_vs_course_absolute_difference_max_deg': float(np.max(difference)),
        }
        with (OUT / f'盒{box}_离线航向诊断.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['距公共起点秒', '去零偏陀螺积分角度度', 'GNSS十秒位移方向度',
                        '十秒平均行进速度米每秒', '行进方向可对照'])
            for i in range(len(t)):
                w.writerow([int(t[i]), float(np.degrees(yaw[i])), float(np.degrees(course[i])),
                            float(speed[i]), int(valid[i])])
        # 角度在±180度处有数学跳变，画环形角差以避免造成真实姿态突跳的错觉。
        ax.scatter(t[valid][::5] / 60, difference[::5], s=2, alpha=.55,
                   label='陀螺积分角与GNSS行进方向之差')
        ax.axhline(np.percentile(difference, 95), color='#d55e00', ls='--', lw=.8,
                   label='95%分位')
        ax.set_ylim(0, 90)
        ax.set_ylabel(f'{box}盒角差（度）')
        ax.grid(alpha=.25)
        ax.legend(loc='upper right')
    axes[-1].set_xlabel('距三盒公共记录开始时间（分钟）')
    fig.tight_layout()
    fig.savefig(OUT / 'IMU积分角与GNSS行进方向角差.png', dpi=180)
    plt.close(fig)
    # 离线位姿草表：位置完全来自GNSS；角度来自陀螺积分并用起步行进方向定初值。
    # 未测车体/IMU安装方向，故此表不能充当RTE输出或姿态精度真值。
    last = min(int(yaw_series[b][0][-1]) for b in BOXES)
    first_yaw = max(yaw_series[b][2] for b in BOXES)
    with (OUT / 'GNSS辅助离线相对位姿.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['距公共开始秒', '202相对201东向米', '202相对201北向米',
                    '203相对201东向米', '203相对201北向米',
                    '201航向代理角度', '202相对201航向代理角度', '203相对201航向代理角度',
                    '航向代理角已用起步方向定初值'])
        for sec in range(0, last + 1):
            positions = {}
            for box, track in tracks.items():
                positions[box] = np.array([np.interp(sec, track[:, 0] * 60, track[:, axis])
                                           for axis in (1, 2)])
            rel2 = positions[202] - positions[201]
            rel3 = positions[203] - positions[201]
            if sec < first_yaw:
                w.writerow([sec, *rel2, *rel3, '', '', '', 0])
            else:
                angles = {box: np.interp(sec, yaw_series[box][0],
                                         np.unwrap(yaw_series[box][1])) for box in BOXES}
                w.writerow([sec, *rel2, *rel3,
                            float(np.degrees(angle(angles[201]))),
                            float(np.degrees(angle(angles[202] - angles[201]))),
                            float(np.degrees(angle(angles[203] - angles[201]))), 1])
    (OUT / '离线航向诊断.json').write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(results, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
