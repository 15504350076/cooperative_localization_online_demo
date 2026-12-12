#!/usr/bin/env python3
"""Render data figures from audit CSVs and finished replay results."""
import argparse
import json
from pathlib import Path
import sys
import warnings

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.text import Text
from PIL import Image


def main():
    p = argparse.ArgumentParser()
    p.add_argument('output', type=Path)
    a = p.parse_args()
    out = a.output.resolve()
    sys.path.insert(0, str(out / 'figure_helpers'))
    from setup_style import setup_style
    from visual_qa import audit_layout, render_preview
    from profile_data import profile_data
    setup_style(journal='general', lang='zh', use_sciplots=False)
    # Matplotlib 3.5 cannot subset a TTC collection in PDF Type42 mode.
    # Extract its Simplified-Chinese face into this output directory.
    from fontTools.ttLib import TTCollection
    font_path = out / 'figure_helpers/NotoSansCJKSC-Regular.otf'
    if not font_path.exists():
        collection = TTCollection('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
        candidates = [f for f in collection.fonts if any('Noto Sans CJK SC' in n.toUnicode() for n in f['name'].names if n.nameID == 1)]
        if len(candidates) != 1:
            raise RuntimeError('Cannot identify the Simplified-Chinese font face')
        candidates[0].save(str(font_path))
    plt.rcParams.update({'font.size': 10, 'axes.labelsize': 10, 'axes.titlesize': 11,
                         'xtick.labelsize': 9, 'ytick.labelsize': 9, 'legend.fontsize': 9,
                         'pdf.fonttype': 42, 'svg.fonttype': 'none'})
    figures = out / 'figures'
    figures.mkdir(exist_ok=True)
    qa = {}

    def save(fig, name):
        for text in fig.findobj(Text):
            text.set_fontproperties(FontProperties(fname=str(font_path), size=text.get_fontsize(), weight=text.get_weight()))
        render_preview(fig, str(figures / (name + '_preview.png')), dpi=140)
        issues = audit_layout(fig)
        qa[name] = [list(x) for x in issues]
        if any(s == 'FAIL' for s, text in issues):
            raise RuntimeError(f'Figure QA failed: {name}: {issues}')
        fig.savefig(figures / (name + '.png'), dpi=300, facecolor='white')
        fig.savefig(figures / (name + '.pdf'), facecolor='white')
        fig.savefig(figures / (name + '.svg'), facecolor='white')
        with Image.open(figures / (name + '.png')) as im:
            im.convert('L').save(figures / (name + '_grayscale.png'), dpi=(300, 300))
        plt.close(fig)

    q = json.loads((out / 'quality/quality_result.json').read_text())
    u = pd.read_csv(out / 'quality/own_uwb_records.csv')
    # Run the skill profiler on the full directed raw range records.
    profile = profile_data(str(out / 'quality/own_uwb_records.csv'), group_cols=['src', 'dst'])
    (out / 'quality/uwb_eda_profile.json').write_text(json.dumps(profile, ensure_ascii=False, indent=2, default=str))
    t0 = int(u.stamp_ns.min())
    colors = ['#0072B2', '#D55E00', '#009E73']
    markers = ['.', 'x']
    fig, axes = plt.subplots(3, 2, figsize=(11.5, 8.4), sharex=True, constrained_layout=True)
    for i, edge in enumerate([(1, 2), (1, 3), (2, 3)]):
        for j, pair in enumerate([edge, tuple(reversed(edge))]):
            x = u[(u.src == pair[0]) & (u.dst == pair[1])]
            t = (x.stamp_ns.to_numpy(np.int64) - t0) / 1e9
            for k in [0, 1]:
                axes[i, k].scatter(t, x.distance_m, s=6 if j == 0 else 9,
                                   c=colors[j], marker=markers[j], alpha=.32,
                                   linewidths=.45, label=f'{pair[0]+200}→{pair[1]+200}', rasterized=True)
        values = u[((u.src == edge[0]) & (u.dst == edge[1])) | ((u.src == edge[1]) & (u.dst == edge[0]))].distance_m
        med = float(values.median())
        axes[i, 0].set_ylim(-.2, 8.1)
        axes[i, 1].set_ylim(med - .36, med + .36)
        for k in [0, 1]:
            axes[i, k].set_xlim(-3, 605)
            axes[i, k].set_ylabel('距离（米）')
            axes[i, k].set_title(f'({chr(97+i*2+k)}) {edge[0]+200}—{edge[1]+200} · ' + ('全部原始值' if k == 0 else '常态放大'), loc='left')
            axes[i, k].grid(alpha=.18)
        axes[i, 0].legend(loc='upper right', frameon=False, ncol=2)
    for ax in axes[-1]:
        ax.set_xlabel('自三盒首条本机测距起的消息时间（秒）')
    fig.suptitle('十分钟静止 UWB：保留零值与离群值；右列只放大显示常态', fontsize=14)
    save(fig, '01_uwb_raw_and_zoom')

    fig, axes = plt.subplots(3, 2, figsize=(11.5, 8.4), sharex=True, constrained_layout=True)
    styles = ['-', '--', ':']
    gyro_extents = []
    accel_extents = []
    for i, box in enumerate([201, 202, 203]):
        df = pd.read_csv(out / f'quality/imu_box{box}_one_second.csv')
        for j, axis in enumerate(['x', 'y', 'z']):
            name = f'gyro_{axis}_rad_s'
            y = df[name + '_mean'].to_numpy() * 1000
            axes[i, 0].plot(df.time_s.to_numpy(), y, color=colors[j], linestyle=styles[j], lw=1.1, label=axis.upper())
            gyro_extents.extend([y.min(), y.max()])
            name = f'accel_{axis}_m_s2'
            center = q['boxes'][str(box)]['imu']['axes'][name]['mean']
            y = df[name + '_mean'].to_numpy() - center
            axes[i, 1].plot(df.time_s.to_numpy(), y, color=colors[j], linestyle=styles[j], lw=1.1, label=axis.upper())
            accel_extents.extend([y.min(), y.max()])
        axes[i, 0].set_title(f'({chr(97+i*2)}) 盒{box} · 角速度', loc='left')
        axes[i, 1].set_title(f'({chr(98+i*2)}) 盒{box} · 加速度逐轴偏差', loc='left')
        axes[i, 0].set_ylabel('角速度（毫弧度/秒）')
        axes[i, 1].set_ylabel('Δ加速度（米/秒²）')
        for ax in axes[i]:
            ax.grid(alpha=.18)
            ax.set_xlim(0, 600)
        if i == 0:
            for ax in axes[i]:
                ax.legend(loc='upper right', ncol=3, frameon=False)
    margin = .15
    for ax in axes[:, 0]:
        ax.set_ylim(min(gyro_extents) - margin, max(gyro_extents) + .5)
    for ax in axes[:, 1]:
        ax.set_ylim(min(accel_extents) - .02, max(accel_extents) + .04)
    for ax in axes[-1]:
        ax.set_xlabel('自本盒首条 IMU 消息起的时间（秒）')
    fig.suptitle('静止 IMU 原始量的每秒均值\n加速度逐轴减全程均值以显示波动；坐标轴沿用原消息', fontsize=14)
    save(fig, '02_imu_raw_one_second_means')

    pose_path = out / 'replay_analysis/current_source_pose_records.csv'
    if pose_path.exists():
        pose = pd.read_csv(pose_path)
        frames = pose.drop_duplicates('frame_index').sort_values('frame_index')
        valid = pose[pose.position_valid == 1]
        fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.7), constrained_layout=False)
        fig.subplots_adjust(left=.065, right=.985, bottom=.16, top=.81, wspace=.25)
        for j, node in enumerate([1, 2, 3]):
            d = valid[valid.node_id == node]
            axes[0].scatter(d.x_m, d.y_m, s=5, alpha=.2, color=colors[j], marker=['s', 'x', '.'][j], rasterized=True)
            if len(d):
                x, y = d.x_m.median(), d.y_m.median()
                axes[0].scatter([x], [y], marker='o', s=45, c=colors[j], edgecolor='white', linewidth=.7)
                axes[0].annotate(f'{node+200}: ({x:.2f}, {y:.2f}) m', (x, y), xytext=(-8 if node == 2 else 7, 10),
                                 ha='right' if node == 2 else 'left', textcoords='offset points', fontsize=9)
        axes[0].set_title('(a) 有效帧的三车相对位置', loc='left')
        axes[0].set_xlabel('规范三角形 X（米）')
        axes[0].set_ylabel('规范三角形 Y（米）')
        axes[0].set_aspect('equal', adjustable='box', anchor='N')
        axes[0].set_xlim(-.4, 5.6)
        axes[0].set_ylim(-.4, 2.8)
        for j, key in enumerate(['node2_x_m', 'node3_x_m', 'node3_y_m']):
            node = 2 if key.startswith('node2') else 3
            axis = 'x_m' if '_x_' in key else 'y_m'
            d = valid[valid.node_id == node]
            x = (d.stamp_ns.to_numpy(np.int64) - int(pose.stamp_ns.min())) / 1e9
            values = d[axis].to_numpy().copy()
            values[np.r_[False, np.diff(x) > .3]] = np.nan
            axes[1].plot(x, values, color=colors[j], lw=.55, linestyle=styles[j], alpha=.8,
                         label=['202-X', '203-X', '203-Y'][j])
        axes[1].set_title('(b) 原速回放输出的坐标变化', loc='left')
        axes[1].set_xlabel('自首帧输出起的消息时间（秒）')
        axes[1].set_ylabel('相对坐标（米）')
        axes[1].legend(loc='upper right', frameon=False, ncol=3)
        axes[1].set_xlim(0, 600)
        axes[1].set_ylim(1.45, 5.35)
        for ax in axes:
            ax.grid(alpha=.18)
        fig.suptitle('当前源码纯 UWB 回放：相对队形及静止离散，不含位置真值', fontsize=14, y=.97)
        save(fig, '03_current_source_replay_formation')
    (figures / 'figure_layout_audit.json').write_text(json.dumps(qa, ensure_ascii=False, indent=2))
    print(json.dumps({'figures': list(qa), 'layout_issues': qa}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
