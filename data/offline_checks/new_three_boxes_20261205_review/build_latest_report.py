#!/usr/bin/env python3
import csv
import hashlib
import html
import json
import shutil
import sys
import zipfile
from pathlib import Path
from datetime import datetime,timezone,timedelta

O=Path(sys.argv[1]);R=O.parents[2]
def load(name):return json.loads((O/name).read_text())
Q=load('quality_summary.json');S=load('evaluation_summary.json');P=load('phase_summary.json');T=load('rte_summary.json');I=load('source_integrity.json');C=load('rte_cases_protocol.json');G=load('gap_crosscheck.json')
assert len(Q['boxes'])==3 and I['all_matched'] and I['count']==54
assert all(v['ready']==0 for v in T['cases'].values())
parts=[]
def p(t):parts.append('<p>'+t+'</p>')
def h(t):parts.append('<h2>'+t+'</h2>')
def table(head,rows):
    parts.append('<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(x))+'</th>' for x in head)+'</tr></thead><tbody>')
    for row in rows:parts.append('<tr>'+''.join('<td>'+html.escape(str(x))+'</td>' for x in row)+'</tr>')
    parts.append('</tbody></table></div>')
def fig(name,caption):parts.append('<figure><img src="figures/'+name+'.png" alt="'+html.escape(caption)+'"><figcaption>'+caption+'</figcaption></figure>')
def local(t):return datetime.fromtimestamp(t/1e9,timezone(timedelta(hours=8))).strftime('%Y-%m-%d %H:%M:%S')
parts.append('<h1>12月5日三盒新数据质量与协同定位分析</h1>')
p(f"共同Header区间：{local(S['common_start_ns'])}—{local(S['common_end_ns'])}（UTC+8），{S['common_span_s']/60:.2f}分钟。")
parts.append('<div class="finding"><strong>主要结论：</strong>本组包含约140米的往返运动，UWB与GNSS间距变化总体一致；当前主要限制为运动段三边覆盖下降、203盒IMU长空档，以及既有RTE入口的初始化和断流恢复条件。有效间距样本的统计须与缺解覆盖同时评价。</div>')
table(['项目','结果'],[
 ['文件与数据库',f"54个文件，{I['bytes']:,}字节；本次SHA256均与已保存的盒端清单一致，6个数据库完整性快检及元数据计数通过。"],
 ['运动数据','三盒共同记录约56.8分钟，GNSS记录的最大离起点距离约135～143米；运动方式呈往返及分车运动。'],
 ['UWB/GNSS一致性','六个有向测距的差值RMS约1.25～1.48米，绝对差95%分位约2.16～2.66米；该统计描述留出GNSS与UWB的结果差异。'],
 ['几何覆盖','参考201录包内利用双向测距后，约59.9%的已观测轮次簇得到SDK有效几何解；运动包络内约39.9%。'],
 ['RTE诊断','原有评估入口的180秒起始片段和218.32秒连续运动片段均无READY结果；未取得可用于GNSS对照的RTE位姿。']])

h('1. 数据范围、完整性与输入约定')
p('输入为preflight_box201/202/203_20261205_030335对应的三盒原始包及同轮启动、停止记录。本轮仅录制GNSS、UWB与车载IMU，缺少本轮点云和图像记录，因此本报告不包含LIO/VIO性能评价。原包保持原样；读取均采用SQLite只读方式。')
table(['盒号','全包IMU记录数','本机GNSS记录数','本机发出的UWB数','IMU平均记录率/Hz','最大IMU Header间隔/s'],[
 [b,f"{v['streams']['imu']['count']:,}",v['gnss']['count'],f"{v['own_uwb_count']:,}",f"{v['streams']['imu']['rate_hz']:.2f}",f"{v['streams']['imu']['max_gap_s']:.6f}"] for b,v in Q['boxes'].items()])
p('三盒IMU消息头均无回退、重复或零时间；201、202的最大间隔均为6毫秒。快速CDR解码在每盒76个分散样本上与ROS正式反序列化逐值一致。分析仅使用原始角速度、比力和时间，FRD→FLU采用diag(1,−1,−1)，未使用AHRS姿态、位置或速度作为算法输入。平均记录率反映本组收到的数据量，驱动的实际发布率还需独立测量。')
p('GNSS主对照要求三盒消息头跨度不超过200毫秒；实际得到3408组三盒历元，跨度中位数2.051毫秒、最大6.821毫秒。将门限收紧至50毫秒时，历元数仍为3408。UWB最近邻配对门限为100毫秒。上述Header数值配对尚未构成物理采样同步精度验证。')

h('2. 本组运动与分段')
table(['盒号','GNSS东向范围/m','GNSS北向范围/m','最大离本盒首点距离/m','首尾水平距离/m'],[
 [b,f"{v['east_extent_m']:.2f}",f"{v['north_extent_m']:.2f}",f"{v['max_distance_from_own_first_m']:.2f}",f"{v['start_end_distance_m']:.2f}"] for b,v in S['gnss_tracks'].items()])
fig('01_gnss_motion','图1　三盒GNSS在同一固定ENU坐标系中的东、北位置。保留输出量化台阶和往返过程；这些曲线为记录的卫导结果。')
p('采用“任一盒GNSS水平位置在5秒内变化至少3米”识别运动窗口，再取最早与最晚窗口之间的包络。由此形成初始低运动、运动包络、结束低运动三个分析阶段；包络内部包含短暂停留。该分段来自数据变化，现场动作与安装状态仍需记录支持。')
names={'initial_quiet':'初始低运动','motion_envelope':'运动包络','final_quiet':'结束低运动'}
table(['阶段','距共同开始/min','时长/min','参考201有效几何解/已观测簇','有效比例','有效三角形中Q<0.05比例'],[
 [names[v['name']],f"{(v['start_ns']-S['common_start_ns'])/60e9:.2f}—{(v['end_ns']-S['common_start_ns'])/60e9:.2f}",f"{v['duration_s']/60:.2f}",f"{v['valid']:,}/{v['observed_clusters']:,}",f"{100*v['valid_fraction_of_observed']:.1f}%",f"{100*v['triangle_shape']['fraction_below_0_05']:.1f}%"] for v in P['phases']])
p('表中的瞬时三角形指标Q=2√3×底边×高度/三边平方和，正三角形为1，共线时为0；0.05仅作本报告的扁平形状标记。小范围测距差异在扁平队形中可能造成较大的坐标变化，几何求解有效还须结合形状与输入覆盖解释。')

h('3. UWB与卫导的一致性')
p('GNSS按WGS84经纬高转换到ECEF，再投影到共同固定ENU；比较同时保留水平距离和三维斜距。以下采用UWB减GNSS三维斜距。GNSS独立留出，未进入RTE滤波、初始位置或航向；运动片段选择使用了GNSS的运动范围标签。')
table(['方向','匹配数/3408','匹配覆盖率','平均差/m','差值RMS/m','绝对差P95/m'],[
 [str(int(k[0])+200)+'→'+str(int(k[1])+200),v['matched'],f"{100*v['coverage']:.1f}%",f"{v['difference']['mean']:+.3f}",f"{v['difference']['rms']:.3f}",f"{v['difference']['abs_p95']:.3f}"] for k,v in S['directional_consistency'].items()])
fig('02_uwb_gnss_consistency','图2　左列保留各盒本机发出的双向原始UWB与GNSS斜距，右列显示满足时间匹配条件的正值测距差。前向为标题中前一盒指向后一盒。所有匹配差值均参与统计。')
p('均值在前后阶段改变符号。例如201→202在初始低运动、运动包络和结束低运动阶段的平均差分别为'+ '、'.join(f"{v['directional']['12']['difference']['mean']:+.3f}" for v in P['phases'])+'米。仅看全程均值会掩盖这种时变差异。')
table(['GNSS盒号','东向方差中位数/m²','北向方差中位数/m²','高向方差中位数/m²','状态'],[
 [b,f"{v['gnss']['cov_e']['median']:.3f}",f"{v['gnss']['cov_n']['median']:.3f}",f"{v['gnss']['cov_u']['median']:.3f}",'全部status=0'] for b,v in Q['boxes'].items()])
p('全部10247条GNSS的经纬度数值都可由float32精确表示，当地可见数值间隔约为纬向0.42米、经向0.70米；精度损失的具体环节尚未定位。当前消息也未确认RTK固定解。上表差值包含GNSS误差、UWB误差、时间差及未知天线杆臂，属于结果一致性评价。亚米级定位验收仍需独立参考。')

h('4. 纯UWB几何：方向利用与覆盖')
p('直接调用现有zju_coop_solve_three_node_formation公开SDK函数，最小三角形高度0.001米。三盒坐标以201为原点、201→202为+X，203取+Y分支；共同北向与车头航向仍需其他信息。离线按rolling与时间共同分簇，复用计数器在相隔100毫秒以上时分开；三边最大时间跨度10毫秒。')
table(['输入方案','共同区间已观测簇','满足10ms三边','SDK有效几何解','有效比例'],[
 [label,v['clusters'],v['complete_within_10ms'],v['valid'],f"{100*v['valid']/v['clusters']:.1f}%"] for key,label in [('formation','固定三方向：1→2、1→3、2→3'),('formation_pooled','汇聚三盒本机的六方向'),('formation_reference201','只用参考201实际录到的六方向')] for v in [S[key]]])
p('双向方案仅纳入正值有限测距，按时间先后选取最早齐三边的10毫秒窗口；每方向取最早值，同一边的两个方向等权平均。方案的输入方向与观测簇分母不同，用于检查可用输入覆盖。这里未复现ROS/DDS实时等待与调度。')
p('参考201方案中，有效解占已观测簇约59.9%；在满足齐边和时间条件的簇中，几何通过率约'+f"{100*S['formation_reference201']['valid']/S['formation_reference201']['complete_within_10ms']:.1f}%"+'。运动包络内的有效比例降至约39.9%，因此当前更突出的限制是同期三边供应。完全未被观测到的轮次不包含在该分母中。')
table(['双向边','同轮且50ms内正值配对数','双向绝对差P95/m','双向最大绝对差/m'],[
 [str(int(k[0])+200)+'—'+str(int(k[1])+200),v['n'],f"{v['abs_p95']:.3f}",f"{max(abs(v['min']),abs(v['max'])):.3f}"] for k,v in S['reciprocal'].items()])
p('多数双向读数接近，同时保留201—203边约17.31米的单次双向差峰值。双向接近描述两个方向相互一致，两者可能共享环境或系统偏差。逐条异常可从双向差CSV按rolling和Header回查。')
fig('03_sampling_and_geometry','图3　IMU逐秒记录数、角速度原始量与参考201同轮双向几何输出。第三面板按10秒统计已观测簇；部分时间段三边供应明显不足。')

h('5. 203盒IMU空档的独立复核')
p(f"203共有50处超过100毫秒的相邻Header间隔，最长47.731217秒；将这些大间隔各扣除1毫秒后的合计约{P['imu203_missing_gap_duration_sum_s']:.2f}秒。最长三盒共同连续IMU段为232.88秒，分段以100毫秒及回退为边界。")
table(['大间隔序号','Header间隔/s','录包时间间隔/s','同区间本机GNSS数','同区间本机UWB数'],[
 [i+1,f"{float(x['header_gap_ms'])/1000:.6f}",f"{float(x['record_gap_ms'])/1000:.6f}",x['gnss_inside'],x['own_uwb_inside']] for i,x in enumerate(G['largest_gaps'])])
p('最长空档对应的录包时间间隔约47.732秒，同区间仍有48条GNSS与610条本机UWB。该证据把排查范围缩小至IMU发布、传输及该路录制链路；原包尚不足以区分具体环节。此次未启停或修改设备方程序、授时服务与原始数据。')

h('6. RTE实际诊断及当前限制')
p('使用未经修改的tools/evaluate_rte.cpp，验证源码与已核验SDK/RTE库哈希后重新编译；两套RTE自检通过。原始IMU保持原采样频率，未使用重采样输入。RTE采用5秒窗、10米初始运动跨度及原有可观测性、残差、不确定度和多解门禁。各车局部原点与航向零点独立定义；等高、零杆臂与初速零作为显式条件。')
table(['案例','实际时长/s','物理快照数','READY','成功修正','观察'],[
 ['共同记录起始片段',f"{T['cases']['startup_prefix']['duration_s']:.2f}",T['cases']['startup_prefix']['rows'],T['cases']['startup_prefix']['ready'],T['cases']['startup_prefix']['max_corrections'],'三盒静态初始化通过；203在117.95秒首次断流后进入fault。'],
 ['最长连续运动片段',f"{T['cases']['longest_motion_interval']['duration_s']:.2f}",T['cases']['longest_motion_interval']['rows'],T['cases']['longest_motion_interval']['ready'],T['cases']['longest_motion_interval']['max_corrections'],'201、202未通过静态初始化；203在70.05秒后有局部惯导状态。']])
p('每例均排除输入结束后延1秒的陈旧状态探针。上述为有界诊断，未作为57分钟RTE完整性能试验。运动片段依据连续性与GNSS范围选取，开头10秒三盒GNSS位移约14.05、19.67、12.65米，体现运动中途重启时初始速度条件的重要性。')
p('起始片段中，203在117.95秒进入的fault在原评估入口中保持锁定，后续IMU不再更新该车局部状态。由此可推知，沿用该入口继续输入余下长包，也无法自动恢复新鲜的三车状态。运动片段又未具备三车同时完成静态初始化的输入条件。当前两个诊断均没有可用于GNSS比较的RTE位姿，非READY默认零坐标与零RMS未计入误差。')
p('本轮已盘点纯UWB几何、本地惯导、联合/分布式惯导与RTE入口。联合/分布式惯导的全局或相对初始化及外参条件尚未实测核实，本轮未评价其定位性能；此前数据上的发散结论也未外推为新数据的结果。')

h('7. 下一阶段的优先项')
table(['优先项','可验证的处理目标'],[
 ['203单路IMU链路','在同一时间窗对照驱动发布数、ROS接收数和录包数，确认长空档出现环节；保持原始样本和日志。'],
 ['RTE输入与恢复','定义断流后的分段、坐标重建及初始速度处理；在经过核实的静止起步与后续真实相对运动条件下测试。'],
 ['运动段UWB覆盖','按参考201方案逐边统计缺项与距离、遮挡和接收端状态的关系，保留全部异常值。'],
 ['定位精度评价','核实天线杆臂、传感器安装几何、物理时间定义与独立参考，再评价位置及航向误差。']])
h('8. 可复核结果')
p('<a href="quality_summary.json">全量质量统计</a> · <a href="evaluation_summary.json">几何与卫导统计</a> · <a href="phase_summary.json">分段统计</a> · <a href="rte_summary.json">RTE诊断</a> · <a href="uwb_gnss_consistency.csv">逐时刻卫导对照</a> · <a href="source_integrity.json">54项源文件核验</a>')
body=''.join(parts)
for phrase in ['TODO','TBD','占位','工作区','导出成功','不是','而是']:assert phrase not in body,phrase
css='body{font:16px/1.8 "Microsoft YaHei","Noto Sans CJK SC",sans-serif;background:#f4f6f8;color:#18242c;margin:0}main{max-width:1180px;margin:25px auto;background:white;padding:36px}h1{font-size:29px}h2{font-size:23px;border-bottom:1px solid #dbe2e7;margin-top:38px}.finding{border-left:4px solid #b66b16;background:#fff5e9;padding:18px}.scroll{overflow:auto}table{border-collapse:collapse;width:100%;font-size:14px;margin:20px 0}th,td{border:1px solid #d8e1e7;padding:9px 10px;text-align:left}th{background:#eef3f6}img{width:100%;height:auto}figure{margin:28px 0}figcaption{font-size:14px;color:#52616a}a{color:#006a98}@media(max-width:650px){main{margin:0;padding:16px}h1{font-size:24px}}'
doc='<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>12月5日三盒新数据分析</title><style>'+css+'</style></head><body><main>'+body+'</main></body></html>'
name='三盒新数据分析_20261205';(O/(name+'.html')).write_text(doc,encoding='utf-8')
bundle=O/'review_bundle';bundle.mkdir(exist_ok=False)
files=[p for p in O.iterdir() if p.is_file() and (p.suffix in ['.json','.csv','.py','.log','.html']) and not p.name.endswith('_rte_input.csv')]
for p in files:shutil.copy2(p,bundle/p.name)
shutil.copytree(O/'figures',bundle/'figures')
evidence=bundle/'source_evidence';evidence.mkdir()
for f in ['tools/evaluate_rte.cpp','ros2/zju_coop_bringup/config/rte_fusion.yaml','include/zju_coop/c_api.h','ros2/zju_coop_ros2/src/cooperative_fusion_node.cpp']:
    p=evidence/f;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(R/f,p)
(bundle/'运行条件与证据索引.md').write_text(f'''# 运行条件与证据索引

主报告：{name}.html。所有链接与图表均可离线阅读。

完整Ubuntu结果：{O}

原始数据位于项目data/preflight_box201_20261205_030335_231897、preflight_box202_20261205_030335_363522、preflight_box203_20261205_030335_799572。本次source_integrity.json逐项与已保存的盒端SHA256清单比较，54项一致。输入包括原包和同轮正式启动/停止记录。

运行环境已具备Ubuntu22.04、ROS2 Humble和install/three-box-analysis/setup.bash、NumPy、SciPy、Matplotlib及g++。主机副本用于阅读；原始bag、完整IMU派生二进制和两段RTE输入CSV继续保留在Ubuntu，未附进本包。原始程序和服务均保持原状。

数据处理顺序：quality_latest.py全量只读解码及核验；evaluate_latest.py执行卫导匹配与固定三方向SDK几何；supplement_formation.py补充双向归并及参考201输入；prepare_rte_latest.py和rte_controller.py执行两段原采样率RTE；summarize_phases_and_rte.py复算分段与状态；plot_latest.py和figure_controller.py生成并检查图表。

本次新脚本的输出目录参数均为当前结果目录；重新全流程复算应使用新空目录，避免覆盖已封存结果。quality_latest.py依赖既有latest_three_boxes_20261203_184904/quality_recheck.py中的已验证CDR解码；绘图样式和字体来自该既有结果的figure_helpers。RTE控制器记录了实际源码、编译和自检命令，SDK/RTE库复用此前隔离构建，并重新核对哈希。几何函数ABI初始化、3-4-5三角形及结构大小已在本轮实际检查。

统计口径：质量表为全包计数；几何主统计限三盒全部所选流的共同Header区间。滚动序号相同仍要求时间接近；参考201和三盒汇聚是两个输入条件，不能把汇聚后的缺项比例当作实盒单端丢包率。phase_summary.json的运动包络使用GNSS5秒3米阈值，仅作分析分段。

GNSS仅作一致性参考和片段运动标签，不输入RTE初始位姿或滤波。每方向1Hz附近的最近邻对照限100ms；三盒GNSS主匹配限200ms，实际全部满足50ms。RTE只比较READY且initialized的有效状态；两段均无有效状态，GNSS差值未定义。每段末尾额外1秒step仅为陈旧状态探针，已排除。

check_figure.py为科研绘图技能的文件检查器；figure_export_result.json及PDF字体信息给出实际文件级验证，figure_layout_audit.json保存文字边界审计。图表PNG及灰度图经查看后才执行PDF/SVG输出。
''',encoding='utf-8')
manifest={p.relative_to(bundle).as_posix():{'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in bundle.rglob('*') if p.is_file()}
(bundle/'result_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
archive=O/(name+'.zip')
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in bundle.rglob('*'):
        if p.is_file():z.write(p,p.relative_to(bundle).as_posix())
with zipfile.ZipFile(archive) as z:assert z.testzip() is None
print(json.dumps({'report':str(O/(name+'.html')),'archive':str(archive),'files':len(manifest)+1,'zip_bytes':archive.stat().st_size,'sha256':hashlib.sha256(archive.read_bytes()).hexdigest()},ensure_ascii=False))
