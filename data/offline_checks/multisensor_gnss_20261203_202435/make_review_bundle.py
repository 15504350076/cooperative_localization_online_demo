#!/usr/bin/env python3
import hashlib
import json
import shutil
import sys
import zipfile
from pathlib import Path

out=Path(sys.argv[1]).resolve();prior=out.parent/'latest_three_boxes_20261203_184904'
bundle=out/'review_bundle';bundle.mkdir(exist_ok=False)
files=[
 '三盒多传感器融合与卫导对照_20261203.html',
 'gnss_comparison.json','gnss_eda_profile.json','fusion_input_protocol.json','fusion_run_protocol.json',
 'multisensor_summary.json','fusion_eda_profile.json','adapter_controls_results.json','adapter_controls_protocol.json',
 'source_snapshot_verification.json','source_and_artifact_verification.json','expected_source_hashes.json',
 'gnss_box201_own_enu.csv','gnss_box202_own_enu.csv','gnss_box203_own_enu.csv','gnss_matched_triads.csv',
 'uwb_vs_gnss_matched.csv','all_methods_gnss_common_epochs.csv','fusion_nominal_distances.csv','fusion_rotated_distances.csv',
 'compare_gnss.py','prepare_fusion_inputs.py','align_imu_grid.py','analyze_fusion_cases.py','replay_imu_uwb.cpp',
 'plot_gnss_comparison.py','plot_fusion_comparison.py','run_adapter_controls.py','build_multisensor_report.py','make_review_bundle.py',
 'replay_imu_uwb_final','compile_final.log','full_nominal.log','full_rotated.log','raw_30s.log','ideal_30s.log',
 'ideal_constant_range_30s.log','trial_aligned200_30s.log','trial_200hz_30s.log']
files += [str(p.relative_to(out)) for p in (out/'figures').iterdir() if p.is_file()]
for folder in ['fusion_aligned200_nominal_full','fusion_aligned200_rotated_full','fusion_raw_nominal_30s',
 'fusion_aligned200_nominal_30s','fusion_200hz_nominal_30s',
 'ideal_stationary_adapter_control/fusion_aligned200_nominal_30s',
 'ideal_constant_range_control/fusion_aligned200_nominal_30s']:
    files += [folder+'/'+name for name in ['summary.json','initialization.csv','state_records.csv','range_diagnostics.csv']]
for f in files:
    dest=bundle/f;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(out/f,dest)
(bundle/'previous_audit').mkdir()
for f in ['integrity_result.json','quality_result.json','cross_rolling_audit.json']:
    shutil.copy2(prior/f,bundle/'previous_audit'/f)

fence=chr(96)*3
readme=f'''# 运行条件与证据索引

主报告：三盒多传感器融合与卫导对照_20261203.html。图表依赖同目录figures，离线打开即可。

## 范围

既有SDK的离线条件试算与GNSS留出一致性比较。两个完整融合案例均发散；summary.json中的ok表示适配程序正常执行结束，valid_frames表示SDK输出标志，均不代表算法精度或系统验收通过。原样异步IMU短测的快照时间为0，其状态只能按time_s成组三节点读取，不得并入正式GNSS评价。

## 本机复算条件

Ubuntu 22.04.5已有ROS 2 Humble、cooperative_interfaces、NumPy、SciPy、Matplotlib、pandas及g++。以下路径记录实际依赖，原始包、源程序和派生大体积输入保持原位。本包未附21GB原始包和全部IMU二进制；完整派生输入位于本次Ubuntu结果目录的inputs。

- 项目：{out.parents[2]}
- 原包：{out.parents[2]}/data/field_support_20261202/static_10min_three_groups/第1组
- 既有纯UWB及解码依赖：{prior}
- 本次完整结果：{out}
- SDK：{prior}/sdk

主机副本用于阅读与复核；完整计算在上述Ubuntu环境完成。图表样式辅助脚本和字体来自既有结果的figure_helpers目录。

## 复算顺序

需创建全新的空输出目录，避免覆盖已记录结果；将本包代码复制到该目录。以下命令中OUT由操作者设为新目录，SDK为上述已验证SDK路径。GNSS脚本先加载既有ROS环境。

{fence}bash
source /opt/ros/humble/setup.bash
source {out.parents[2]}/install/ros2-uwb-online/setup.bash
python3 compare_gnss.py "$OUT"
python3 prepare_fusion_inputs.py "$OUT"
python3 align_imu_grid.py "$OUT"
g++ -std=c++17 -O2 -Wall -Wextra -Werror replay_imu_uwb.cpp -I"$SDK/include" -L"$SDK/lib" -lzju_coop -Wl,-rpath,"$SDK/lib" -o "$OUT/replay_imu_uwb_final"
"$OUT/replay_imu_uwb_final" "$OUT" aligned200 -1 nominal
"$OUT/replay_imu_uwb_final" "$OUT" aligned200 -1 rotated
python3 run_adapter_controls.py "$OUT"
python3 analyze_fusion_cases.py "$OUT"
python3 plot_gnss_comparison.py "$OUT"
python3 plot_fusion_comparison.py "$OUT"
{fence}

prepare_fusion_inputs.py从原始只读bag解码角速度和比力；AHRS姿态字段不作为输入。align_imu_grid.py记录分段线性积分、5ms边界与200Hz平均输入。GNSS仅用于比较；初始航向、零杆臂和初始等高等假设均在主报告明确列出。

## 数据含义

- gnss_comparison.json：599个GNSS共同历元，575组UWB匹配与量化、协方差统计。
- all_methods_gnss_common_epochs.csv：初始化后567个共同评价时刻；纯UWB、纯惯导、两组融合及GNSS三维/水平距离。
- fusion_*_full/state_records.csv：每个时间戳连续三节点；绝对状态为SDK内部名义导航坐标，共同水平轴未标定为实测北向。
- range_diagnostics.csv：processing与update数值的枚举定义见原项目include/zju_coop/c_api.h。真正接受更新同时要求filter_updated=1且update=0。
- adapter_controls_results.json：理想静止/常值测距为接口排查，不能计入实测性能。
- source_snapshot_verification.json：本轮开始时捕获的15个源文件/说明文档与结束时SHA256一致。
- source_and_artifact_verification.json：SDK、适配器、旧安装程序哈希，图形边界审核及PDF字体嵌入信息。
- previous_audit：上一阶段同日只读检查证据，含60个原始文件的清单哈希复核；本轮未再次全量散列21GB原包。

本包只包含本轮和已完成审计的证据副本。实际传感器前端、时钟服务、厂家程序和原始包未在本轮修改。
'''
(bundle/'运行条件与证据索引.md').write_text(readme,encoding='utf-8')
manifest={}
for p in sorted(bundle.rglob('*')):
    if p.is_file():manifest[p.relative_to(bundle).as_posix()]={'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}
(bundle/'result_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
archive=out/'三盒多传感器融合与卫导对照_20261203.zip'
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in sorted(bundle.rglob('*')):
        if p.is_file():z.write(p,p.relative_to(bundle).as_posix())
with zipfile.ZipFile(archive) as z:assert z.testzip() is None
print(json.dumps({'bundle':str(bundle),'archive':str(archive),'file_count':len(manifest)+1,'zip_bytes':archive.stat().st_size,'zip_sha256':hashlib.sha256(archive.read_bytes()).hexdigest()},ensure_ascii=False))
