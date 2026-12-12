#!/usr/bin/env python3
"""同一段实测UWB/GNSS数据上的三种二维相对位置离线对照。"""

import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from analyze_multiday_inertial_20261212 import trajectory
from analyze_uwb_aided_inertial_20261212 import ranges

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "data/analysis_20261210/逐秒相对几何对照.csv"
PRIOR = ROOT / "data/uwb_aided_inertial_20261212/12月10日_逐秒相对位置.csv"
OUT = ROOT / "data/relative_methods_20261212"
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False})


def main():
    prior = list(csv.DictReader(PRIOR.open(encoding="utf-8-sig", newline="")))
    geometry = list(csv.DictReader(SOURCE.open(encoding="utf-8-sig", newline="")))
    origin = 1796888137.0  # 与既有12月10日IMU+UWB结果完全相同的起点。
    geometry = [row for row in geometry if origin <= float(row["GNSS_Header秒"]) <= origin + 120]
    t_prior = np.array([float(row["共同起点后秒"]) for row in prior])
    t = np.array([float(row["GNSS_Header秒"]) - origin for row in geometry])

    def values(column):
        return np.interp(t, t_prior, [float(row[column]) for row in prior])

    reference = {box: np.column_stack([values(f"{box}GNSS东"), values(f"{box}GNSS北")])
                 for box in (202, 203)}
    imu_uwb = {box: np.column_stack([values(f"{box}加UWB东"), values(f"{box}加UWB北")])
               for box in (202, 203)}
    initial_202 = reference[202][0]
    initial_203 = reference[203][0]
    heading = math.atan2(initial_202[1], initial_202[0])
    axis = np.array([math.cos(heading), math.sin(heading)])
    side = np.array([-axis[1], axis[0]])
    sign = 1 if np.dot(initial_203, side) >= 0 else -1
    triangle = {202: [], 203: []}
    for row in geometry:
        d12 = float(row["UWB_201到202米"])
        x3 = float(row["UWB_203局部X米"])
        y3 = float(row["UWB_203局部Y米"])
        triangle[202].append(d12 * axis)
        triangle[203].append(x3 * axis + sign * y3 * side)
    triangle = {box: np.asarray(points) for box, points in triangle.items()}

    # 与既有IMU+UWB试算使用完全相同的起点GNSS位置和前后5秒速度初值。
    folder = ROOT / "data/analysis_20261210"
    gnss_start = json.loads((folder / "总览统计.json").read_text())["common_header_start_ns"]
    positions, speeds = {}, {}
    for box in (201, 202, 203):
        stamps, east_north = trajectory(folder, box, gnss_start)
        positions[box] = np.array([np.interp(origin, stamps, east_north[:, j]) for j in range(2)])
        speeds[box] = np.array([(np.interp(origin + 5, stamps, east_north[:, j]) -
                                 np.interp(origin - 5, stamps, east_north[:, j])) / 10
                                for j in range(2)])
    state = np.array([*(positions[202] - positions[201]), *(speeds[202] - speeds[201]),
                      *(positions[203] - positions[201]), *(speeds[203] - speeds[201])])
    covariance = np.diag([.25, .25, .09, .09] * 2)
    identity = np.eye(8)
    dt = .02
    transition = np.eye(8)
    noise = np.zeros((8, 8))
    for offset in (0, 1, 4, 5):
        transition[offset, offset + 2] = dt
        noise[offset, offset] = dt**3 * .2**2 / 3
        noise[offset, offset + 2] = noise[offset + 2, offset] = dt**2 * .2**2 / 2
        noise[offset + 2, offset + 2] = dt * .2**2
    measurements = ranges("12月10日", folder, origin, origin + 120)
    index = 0
    cv_trace = []
    for step in range(6001):
        if step:
            state = transition @ state
            covariance = transition @ covariance @ transition.T + noise
        now = origin + step * dt
        while index < len(measurements) and measurements[index][0] <= now:
            _, src, dst, observed = measurements[index]
            index += 1
            pair = (src, dst)
            if pair == (201, 202):
                delta = state[:2]
            elif pair == (201, 203):
                delta = state[4:6]
            else:
                delta = state[4:6] - state[:2]
            predicted = np.linalg.norm(delta)
            if predicted < .1:
                continue
            jacobian = np.zeros(8)
            direction = delta / predicted
            if pair[0] == 202:
                jacobian[:2] = -direction
            jacobian[4:6] = direction if pair[1] == 203 else 0
            if pair == (201, 202):
                jacobian[:2] = direction
            variance = jacobian @ covariance @ jacobian + .5**2
            residual = observed - predicted
            if residual**2 / variance > 25:
                continue
            gain = covariance @ jacobian / variance
            state += gain * residual
            updated = identity - np.outer(gain, jacobian)
            covariance = updated @ covariance @ updated.T + .5**2 * np.outer(gain, gain)
        cv_trace.append([*state[:2], *state[4:6]])
    cv_trace = np.asarray(cv_trace)
    cv_uwb = {box: np.column_stack([np.interp(t, np.arange(6001) * dt, cv_trace[:, offset + j])
                                    for j in range(2)])
              for box, offset in ((202, 0), (203, 2))}

    OUT.mkdir(parents=True, exist_ok=True)
    summary = {"数据": f"2026-12-10三盒实测，120秒机动窗口；同{len(t)}个有效几何历元评价；递推法读取同{len(measurements)}条逐边测距",
               "参考": "同期GNSS相对位置；起点及初速度使用GNSS，不是独立真值",
               "二维位置差RMSE米": {}}
    with (OUT / "逐历元方法对照.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["共同起点后时间秒", "盒号", "GNSS相对东米", "GNSS相对北米",
                         "三边测距加起点GNSS定向东米", "三边测距加起点GNSS定向北米",
                         "恒速模型加UWB东米", "恒速模型加UWB北米",
                         "IMU加UWB东米", "IMU加UWB北米"])
        for index, stamp in enumerate(t):
            for box in (202, 203):
                writer.writerow([stamp, box, *reference[box][index], *triangle[box][index],
                                 *cv_uwb[box][index], *imu_uwb[box][index]])
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for axis_plot, box in zip(axes, (202, 203)):
        summary["二维位置差RMSE米"][str(box)] = {}
        for name, estimate in (("三边测距＋起点GNSS定向", triangle[box]),
                               ("恒速模型加UWB", cv_uwb[box]),
                               ("IMU加UWB", imu_uwb[box])):
            error = np.linalg.norm(estimate - reference[box], axis=1)
            summary["二维位置差RMSE米"][str(box)][name] = round(float(np.sqrt(np.mean(error**2))), 3)
            axis_plot.plot(t, error, label=name, linewidth=1.3)
        axis_plot.set(title=f"{box}相对201", ylabel="相对GNSS水平位置差（米）")
        axis_plot.grid(alpha=.25)
        axis_plot.legend(loc="upper left")
    axes[-1].set_xlabel("共同起点后时间（秒）")
    fig.tight_layout()
    fig.savefig(OUT / "三种方法同历元位置差.png", dpi=170)
    plt.close(fig)
    (OUT / "方法对照摘要.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
