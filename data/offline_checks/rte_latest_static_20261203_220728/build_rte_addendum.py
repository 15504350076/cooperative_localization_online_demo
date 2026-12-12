#!/usr/bin/env python3
import hashlib
import html
import json
import shutil
import sys
import zipfile
from pathlib import Path

out=Path(sys.argv[1]);root=out.parents[2]
s=json.loads((out/'rte_replay_summary.json').read_text())
p=json.loads((out/'replay_protocol.json').read_text())
a=s['cases']['recorded_raw'];b=s['cases']['ideal_stationary']
q=s['gnss_comparison']
def table(head,rows):
    return '<div class="scroll"><table><tr>'+''.join('<th>'+html.escape(str(x))+'</th>' for x in head)+'</tr>'+''.join('<tr>'+''.join('<td>'+html.escape(str(x))+'</td>' for x in row)+'</tr>' for row in rows)+'</table></div>'
text='''<h1>RTE三盒静止数据回放补充核查</h1><p>2026年12月3日 · 2026年12月2日第一组数据</p>
<h2>1. 已有算法入口</h2>
<p>工程已具备独立的三车相对变换估计（RTE）库、ROS节点与离线评估入口。算法接收三车各自局部坐标系的航位推算状态与UWB测距，估计局部系之间的相对平移与航向，再通过滑动窗口持续修正变换。公共初始位置与航向由算法估计；各局部系的Z轴需要重力对齐，平面模式的高度差及天线杆臂仍需标定或明确假设。</p>
<p>上阶段的45维联合惯导滤波与本次RTE采用不同估计链路，其结果分别评价。RTE当前实现不会将协同修正回灌至各车的本地惯导。</p>
<h2>2. 本次完整回放条件</h2>
<p>独立构建当前源码，直接编译并执行原有tools/evaluate_rte.cpp；生产源码、默认ROS参数与已安装程序保持原样。两套RTE自检运行通过。真实数据入口只使用原始角速度、比力和时间，FRD→FLU采用diag(1,−1,−1)，未输入AHRS姿态、GNSS或位置真值。</p>'''
text+=table(['项目','数值或条件'],[
 ['共同输入区间',f"{(p['common_end_ns']-p['common_start_ns'])/1e9:.6f}秒"],
 ['原始IMU条数',f"{p['raw_imu_count']:,}"],['UWB输入条数',f"{p['range_count']:,}"],
 ['本地惯导初始化','各车分别使用自身开头10秒原始IMU；局部原点与局部航向零点独立设置，未给定车间相对位姿。'],
 ['几何假设','平面模式、局部原点等高、天线杆臂为0；这些是假设，尚未完成物理标定。'],
 ['RTE窗口与样本','5秒滑窗、每边至多128个样本、最少12个双车种子样本、200毫秒最小求解间隔。'],
 ['初始化质量门限','运动跨度10米；测距RMS门限0.3米；初始平移标准差门限0.25米、航向标准差门限0.1弧度；另有可观测性与多解检查。'],
 ['时间与网络','离线按消息头排序，接收时间设为该事件时间；未复现DDS及实盒通信延迟。']])
text+='''<p>10米运动跨度是现有ROS配置与离线评估程序显式设置；独立C接口初始化函数默认值为0。程序在5秒窗口内计算各路局部里程计XY包围盒对角跨度，最大值达到门限才继续初始求解。运动门槛通过后仍要检查可观测性、残差与不确定度。</p>
<h2>3. 实际结果</h2>'''
text+=table(['输入条件','数据时段内快照数','状态计数','READY数','成功修正数'],[
 [label,v['physical_rows'],'；'.join(f'{k}: {n}' for k,n in v['status_counts'].items()),v['ready_rows'],v['max_corrections']]
 for label,v in [('原始IMU航位推算＋实测UWB',a),('理想静止里程计＋实测UWB控制组',b)]])
text+=f"<p>评估程序在输入结束后额外调用一次延后1秒的step，用于检查陈旧状态；上表分别排除{a['excluded_post_input_probe_rows']}、{b['excluded_post_input_probe_rows']}条此类探针记录。两组输出行数不同，源于原始事件与控制组事件时间网格不同；均采用原有评估程序的最小50毫秒输出间隔。</p>"
if not a['ready_rows']:
    text+='<p><strong>真实数据回放没有得到可用RTE初始化或有效位姿。</strong>输出CSV中未初始化阶段的零位置与零rms字段为保留值，不构成零误差或有效队形。</p>'
else:
    text+=f"<p>真实数据中出现{a['ready_rows']}条READY快照。READY描述内部算法状态，仍需独立参考确认分支、精度和可用区间。</p>"
text+='<p>理想静止控制组保持零局部位移，完整时段未满足10米初始化运动门槛。原始IMU积分在静止场景中产生了明显局部位置漂移：</p>'
text+=table(['盒号','局部XY最大模长/m','保存数据复算的5秒窗最大跨度/m'],[
 [j,f"{a['max_local_xy_norm_m'][i]:,.3f}",f"{a['max_saved_5s_window_span_m'][i]:,.3f}"] for i,j in enumerate([201,202,203])])
if a['first_saved_5s_window_span_ge10m_elapsed_s'] is not None:
    text+=f"<p>按保存输出近似复算，约在输入开始后{a['first_saved_5s_window_span_ge10m_elapsed_s']:.3f}秒首次出现5秒窗跨度达到10米。该计算使用约20Hz保存行，内部判定使用更密的状态缓存，两者的首次跨门槛时间可能略有差别。本组记录为静止采集，数值跨度不能直接解释为真实运动激励。</p>"
text+='''<p>本次结果同时受真实运动激励不足、局部惯导漂移及未标定几何条件限制，尚未分离各项贡献。现有测距模型为d=||t+Rz(ψ)p₂−p₁||。在零杆臂、局部位置恒为0的静止控制条件下，航向ψ不影响量测，测距无法单独提供该航向的信息。</p>
<h2>4. 卫导对照边界</h2>'''
probe=json.loads((out/'static_observability_probe.json').read_text())
assert probe['compile_exit']==probe['exit']==0 and all(x['status']==2 and x['samples']==30 and not x['covariance_valid'] for x in probe['cases'])
text+='<p>另经双车RTE公开接口直接输入30个零局部位移、4.75米常值距离样本，空间与平面求解均返回UNOBSERVABLE且协方差无效。该接口没有三车10米运动门槛，验证了静止条件下的信息不足。此项为理想输入控制，未计作实测定位性能。</p>'
if not q['matched_ready_epochs']:
    text+='<p>有效RTE与留出GNSS的匹配时刻数为0，因此本次RTE/GNSS差值及RMS均未定义。保留原有纯UWB与GNSS的一致性对照；未将未初始化坐标纳入误差统计。</p>'
else:
    text+=f"<p>得到{q['matched_ready_epochs']}个READY/GNSS共同历元，按RTE共同状态时间与GNSS消息头匹配，门限100毫秒。以下为三盒间距与GNSS三维斜距的一致性统计，单位米。</p>"
    text+=table(['盒间边','平均差/m','差值RMS/m'],[[e,f"{v['mean_difference_m']:.3f}",f"{v['rms_difference_m']:.3f}"] for e,v in q['metrics'].items()])
text+='''<p>GNSS经纬度量化约0.42/0.70米，消息报告米级水平协方差，且参考点安装偏移未核实；继续作为独立留出的结果一致性对照。</p>
<h2>5. 后续验证条件</h2>
<p>RTE应纳入后续协同定位基线。下一阶段需要具有真实相对运动、足够几何激励和可信局部里程计的数据，并保留未知高度差与杆臂的明确处理。现有IMU航位推算、经验证的LIO/VIO等局部位姿来源可以分别接入同一RTE入口做受控比较，再结合独立距离或位置参考评价。当前静止组适合核查输入、初始化门禁与状态语义。</p>
<h2>6. 结果文件</h2><p><a href="rte_replay_summary.json">完整统计</a> · <a href="rte_recorded_raw_output.csv">原始IMU＋UWB逐时刻输出</a> · <a href="rte_ideal_stationary_output.csv">静止控制组输出</a> · <a href="replay_protocol.json">输入与条件协议</a> · <a href="source_hashes_before.json">源文件哈希</a></p>'''
for phrase in ['TODO','TBD','占位','工作区','不是','而是']:assert phrase not in text,phrase
doc='<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>RTE三盒静止回放补充核查</title><style>body{font:16px/1.8 "Microsoft YaHei",sans-serif;color:#19252e;background:#f4f6f8;margin:0}main{max-width:1150px;margin:25px auto;background:white;padding:36px}h1{font-size:28px}h2{font-size:22px;border-bottom:1px solid #d8e0e5;margin-top:35px}table{border-collapse:collapse;width:100%;font-size:14px;margin:18px 0}td,th{border:1px solid #d8e0e5;padding:9px;text-align:left}th{background:#edf3f7}.scroll{overflow:auto}a{color:#006b9b}@media(max-width:650px){main{margin:0;padding:16px}}</style></head><body><main>'+text+'</main></body></html>'
(out/'RTE三盒静止回放补充核查_20261203.html').write_text(doc,encoding='utf-8')
bundle=out/'review_bundle';bundle.mkdir(exist_ok=False)
files=['RTE三盒静止回放补充核查_20261203.html','rte_replay_summary.json','replay_protocol.json','run_results.json','run_pids.json','source_hashes_before.json',
 'rte_recorded_raw_output.csv','rte_ideal_stationary_output.csv','rte_vs_gnss_ready_only.csv','recorded_raw_window_spans.csv','ideal_stationary_window_spans.csv',
 'prepare_rte_replay.py','analyze_rte_latest.py','build_rte_addendum.py','build_controller.py','build_status.json','run_controller.py',
 'static_observability_probe.json','static_rte_observability_probe.cpp']
files += [p.name for p in out.glob('build_stage_*.log')]
for f in files:shutil.copy2(out/f,bundle/f)
(bundle/'source_evidence').mkdir()
sources=['include/zju_coop/three_vehicle_rte_api.h','include/zju_coop/relative_transform_api.h','src/rte/three_vehicle_rte.cpp','src/rte/relative_transform.cpp','tools/evaluate_rte.cpp','ros2/zju_coop_bringup/config/rte_fusion.yaml','docs/参考/45_三车RTE初始化与IMU航位推算链路说明.md']
for f in sources:
    dst=bundle/'source_evidence'/f;dst.parent.mkdir(exist_ok=True,parents=True);shutil.copy2(root/f,dst)
(bundle/'运行条件.md').write_text(f'''# RTE回放证据

完整运行目录：{out}

直接运行原工程tools/evaluate_rte.cpp，未修改算法源码或ROS配置。build_status.json记录实际构建命令与五阶段退出码；build_stage_2/3为两套RTE自检。原始IMU与测距输入CSV保留在Ubuntu结果目录，体积约289MB，未附入本包；replay_protocol.json包含输入哈希，prepare_rte_replay.py可从上阶段只读派生输入重建。所有原始rosbag继续保留。

RTE三个本地原点和局部航向零点独立定义；没有人为填入三车共同航向或相对变换。未知的高度差和杆臂采用显式零假设。GNSS未用于估计。

两份输出CSV含输入末尾后延1秒的测试探针；rte_replay_summary.json明确排除该行。非READY零坐标与rms默认值不可用于定位误差或GNSS比较。

复算：在已有Ubuntu运行目录执行python3 analyze_rte_latest.py 当前结果目录 上阶段multisensor_gnss结果目录。完整原始回放由run_controller.py调用现有评估程序执行；构建目录和SDK动态库保留原位。主机副本用于离线阅读。
''',encoding='utf-8')
manifest={p.relative_to(bundle).as_posix():{'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in bundle.rglob('*') if p.is_file()}
(bundle/'result_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
archive=out/'RTE三盒静止回放补充核查_20261203.zip'
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in bundle.rglob('*'):
        if p.is_file():z.write(p,p.relative_to(bundle).as_posix())
with zipfile.ZipFile(archive) as z:assert z.testzip() is None
print(json.dumps({'archive':str(archive),'file_count':len(manifest)+1,'zip_bytes':archive.stat().st_size,'zip_sha256':hashlib.sha256(archive.read_bytes()).hexdigest()},ensure_ascii=False))
