#!/usr/bin/env python3
"""汇总12月10日原始IMU+UWB的离线RTE回放与起始静止段漂移。"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'data/analysis_20261210'


def main():
    a = np.genfromtxt(OUT / 'rte_imu_uwb_output.csv', delimiter=',', names=True)
    result = {
        'processed_minutes': float(a['elapsed_s'][-1] / 60),
        'snapshot_rows': len(a),
        'status_counts': {str(int(x)): int(np.sum(a['status'] == x)) for x in np.unique(a['status'])},
        'ready_rows': int(np.sum(a['status'] == 1)),
        'corrections': int(a['corrections'][-1]),
        'accepted_ranges': int(a['accepted_ranges'][-1]),
        'rejected_ranges': int(a['rejected_ranges'][-1]),
        'initial_calibration': [int(a[f'calibration_{n}'][-1]) for n in (1, 2, 3)],
        'local_fault': [int(a[f'fault_{n}'][-1]) for n in (1, 2, 3)],
        'at_10_minutes': {},
    }
    i = int(np.argmin(abs(a['elapsed_s'] - 600)))
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    common_start = json.loads((OUT / '总览统计.json').read_text())['common_header_start_ns']
    for ax, box in zip(axes, (201, 202, 203)):
        n = box - 200
        local = np.hypot(a[f'local_x_{n}'], a[f'local_y_{n}'])
        track = np.loadtxt(OUT / f'盒{box}_GNSS轨迹.csv', delimiter=',', skiprows=1,
                           encoding='utf-8-sig')
        track_t = track[:, 0] * 60
        check_time = (a['timestamp_ns'][i] - common_start) / 1e9
        east = np.interp(check_time, track_t, track[:, 1])
        north = np.interp(check_time, track_t, track[:, 2])
        gnss_displacement = float(np.hypot(east - track[0, 1], north - track[0, 2]))
        result['at_10_minutes'][str(box)] = {
            'local_inertial_displacement_m': float(local[i]),
            'recorded_gnss_displacement_m': gnss_displacement,
        }
        mask = a['elapsed_s'] <= 600
        ax.semilogy(a['elapsed_s'][mask] / 60, np.maximum(local[mask], .1), lw=1,
                    label='仅IMU积分得到的局部位移')
        ax.axhline(max(gnss_displacement, .1), color='#d55e00', ls='--', lw=1,
                   label='该静止段GNSS起终位置差')
        ax.set_ylabel(f'{box}盒位移（米）')
        ax.grid(alpha=.25)
        ax.legend(loc='upper left')
    axes[-1].set_xlabel('起始静止段经过时间（分钟）；纵轴对数刻度，零位移显示为0.1米')
    fig.tight_layout()
    fig.savefig(OUT / '仅IMU积分静止段漂移.png', dpi=180)
    plt.close(fig)
    (OUT / 'RTE原始IMU离线回放摘要.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
