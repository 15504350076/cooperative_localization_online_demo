#!/usr/bin/env python3
"""Generate a source-bounded local analysis report from verified closed outputs."""
import csv
import html
import json
import sys
from pathlib import Path

o=Path(sys.argv[1]);s=json.loads((o/'multisensor_summary.json').read_text())
g=json.loads((o/'gnss_comparison.json').read_text());c=json.loads((o/'adapter_controls_results.json').read_text())
protocol=json.loads((o/'fusion_input_protocol.json').read_text())
n=s['cases']['nominal'];r=s['cases']['rotated']
assert s['common_gnss_epoch_count']==567 and g['matching']['matched_uwb_gnss_epochs']==575
assert n['summary']['frames']==r['summary']['frames']==5885
assert n['summary']['valid_frames']==r['summary']['valid_frames']==5885
parts=[]
def p(t):parts.append('<p>'+t+'</p>')
def h(t):parts.append('<h2>'+t+'</h2>')
def table(headers,rows):
    parts.append('<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(x))+'</th>' for x in headers)+'</tr></thead><tbody>')
    for row in rows:parts.append('<tr>'+''.join('<td>'+html.escape(str(x))+'</td>' for x in row)+'</tr>')
    parts.append('</tbody></table></div>')
def fig(name,caption):
    parts.append('<figure><img src="figures/'+name+'.png" alt="'+html.escape(caption)+'"><figcaption>'+caption+'</figcaption></figure>')
def link(path,label):return '<a href="'+html.escape(path)+'">'+html.escape(label)+'</a>'

parts.append('<h1>三盒多传感器融合试算与卫导对照</h1><p class="subtitle">2026年12月3日 · 2026年12月2日第一组十分钟静止数据</p>')
parts.append('<div class="finding"><strong>当前结论：</strong>既有联合惯导滤波在本组条件试算中发散，尚未形成可用的IMU＋UWB定位结果。GNSS输出存在明显量化，适合作为独立留出的结果对照；当前证据不足以将其作为高精度真值。</div>')
table(['工作','实际结果'],[
 ['IMU＋UWB','完成两组588.56秒离线试算；采用原始角速度和比力，输出出现严重发散。'],
 ['卫导对比','575组UWB/GNSS匹配；三边UWB减GNSS三维斜距的平均差约0.83、0.55、0.63米。'],
 ['统一样本比较','初始化后567个共同GNSS时刻，保留纯UWB、纯惯导及两组融合结果，发散值全部纳入统计。'],
 ['激光与视觉','核查原包话题、点云字段、现有代码和配置；尚未形成可评价的LIO/VIO融合结果。']])

h('1. 对照成立的条件')
p('输入为盒201、202、203的第一组静止数据。卫导仅用于留出对照，未进入融合滤波、静态初始化或航向选择。现有纯UWB输出采用201→202连线定义X轴，缺少实测全局航向；本次主要比较不依赖整体平移与旋转的三盒间距。')
p('GNSS经WGS84经纬高→ECEF→同一固定ENU坐标系投影，分别计算水平距离和三维斜距。三盒本机GNSS共599/600/600条，形成599组共同历元；消息头跨度中位数1.838毫秒、最大5.151毫秒。纯UWB输出的最近邻匹配门限为100毫秒，得到575组。该配对只依据消息头数值，未验证物理采样同步。')
p('GNSS天线、UWB天线与IMU参考点之间的安装偏移尚未核实，比较涉及不同物理参考点；水平距离和三维斜距也分别保留。下文“差值”“差值RMS”均描述传感器结果的一致性，不直接代表定位精度。')

h('2. UWB与卫导的实际差异')
rows=[]
for edge,pair in [('12','201—202'),('13','201—203'),('23','202—203')]:
    v=g['edges'][edge]
    rows.append([pair,f"{v['uwb']['mean']:.3f}",f"{v['gnss_horizontal']['mean']:.3f}",f"{v['gnss_slant']['mean']:.3f}",f"{v['uwb_minus_gnss_slant']['mean']:+.3f}",f"{v['uwb_minus_gnss_slant']['rms']:.3f}"])
table(['盒间边','UWB队形边长均值/m','GNSS水平距离均值/m','GNSS三维斜距均值/m','UWB−GNSS斜距均值/m','差值RMS/m'],rows)
p('上述表格采用相同575组匹配时刻。UWB边长由既有纯UWB回放的有效三盒输出恢复；GNSS两种距离均由各盒自身发布的位置计算。差异可同时包含卫导误差、测距偏差、安装偏移、时间差及现场状态变化，当前数据尚未分离各项贡献。')
fig('01_uwb_gnss_distance_comparison','图1　575组匹配时刻的边长与差值。GNSS水平距离和三维斜距分开展示；三条边的差异均保留。')

h('3. GNSS质量限制')
p('全部1799条本机GNSS记录的经纬度数值都恰好可由float32表示，尽管ROS位置字段采用双精度类型。在当地坐标附近，float32纬度相邻数间距约0.423米，经度相邻数间距约0.703米。盒201全程只有一个经纬度组合；盒202、203的水平输出也呈离散台阶。精度损失发生于接收机、厂商SDK、驱动还是消息赋值环节，目前尚未定位。')
rows=[]
for b in ['201','202','203']:
    v=g['boxes'][b];cov=v['covariance_diagonal_m2']
    rows.append([b,str(v['count']),str(len(v['lat_unique'])),str(len(v['lon_unique'])),f"{cov['e']['median']:.3f}",f"{cov['n']['median']:.3f}",f"{cov['u']['median']:.3f}"])
table(['盒号','记录数','纬度唯一值数','经度唯一值数','东向方差中位数/m²','北向方差中位数/m²','高向方差中位数/m²'],rows)
p('status字段均为0，协方差类型字段均为3；已记录的水平单轴标准差量级约1.1～1.3米。消息字段与现有资料尚未确认RTK固定解。盒201输出坐标恒定同时具有粗量化特征，不能据此推导高定位精度。')
fig('02_gnss_coordinate_quantization','图2　各盒相对自身首点的水平输出及出现次数。显示时保留微米位只用于合并投影舍入差，不表示达到微米精度。')

h('4. IMU＋UWB试算方法与假设')
p('调用现有SDK中的三节点15N联合误差状态滤波器，共45维误差状态；生产源码、SDK动态库和既有安装程序均保持原样。此次为离线原生SDK试算，计算按消息头排序并假设零传输时延，未复现ROS/DDS调度和盒间网络延迟。')
table(['项目','本次设置'],[
 ['IMU输入','只读取原始角速度、比力和时间；FRD→FLU采用diag(1,−1,−1)。AHRS姿态、位置、速度未作为输入。'],
 ['10秒初始化','初始队形取共同前10秒UWB中位数；横滚、俯仰和陀螺零偏采用SDK静态初始化。初始速度按静止条件置零。'],
 ['几何假设','三节点初始高度均设为0；UWB与IMU参考点偏移按0处理。共同坐标的水平朝向未与实测北向标定。'],
 ['航向假设','案例A：[0°,0°,0°]；案例B：[0°,+90°,−90°]。两组均为未标定条件的敏感性试算，未按GNSS结果选择。'],
 ['噪声与零偏','采用SDK默认噪声和初始协方差，加速度计初始零偏置0；本组单静止姿态不足以完成全套IMU标定。'],
 ['统一时间网格','原始三路IMU异步；按分段线性输入积分到共同5毫秒网格，再以区间平均角速度/比力输入200Hz序列。未执行完整圆锥与划桨补偿。'],
 ['评估区间','前10秒初始化后，共588.555822秒；每例353136条IMU输入、31734条测距输入、5885个三节点输出帧。']])
p('默认重力9.80665米/秒²，陀螺与加速度噪声密度分别为10⁻⁴弧度/秒/√Hz、10⁻³米/秒²/√Hz，测距标准差0.1米、NIS门限9。参数直接采用当前实现默认值，尚未按本组设备数据标定。')
p('原样异步IMU的30秒短测中，299个快照的位置有效标志全部为假。源码要求三节点状态时间完全相同；统一时间网格后，两个完整案例均得到5885/5885个有效标记。该标记未能反映后续的状态发散与测距约束失效。')

h('5. 联合滤波结果与异常证据')
table(['案例','被接受测距数/总输入数','末次接受201—202/s','末次接受201—203/s','末次接受202—203/s'],[
 [label,f"{v['summary']['accepted_ranges']}/{v['summary']['range_count']}"]+[f"{v['accepted_by_edge'][e]['last_time_after_init_s']:.3f}" for e in ['12','13','23']]
 for label,v in [('A：航向全0°',n),('B：相对转向±90°',r)]])
p('上述时间均从初始化结束计。案例A与盒202相连的两条测距边分别在21.678秒和15.968秒后再无被接受更新；盒201—203一边继续被约束。案例B全部测距更新在54.845秒后停止被接受，其后约533.71秒仍持续输出“位置有效”。测距未被接受还涉及质量监测和NIS门禁，不能将该比例直接视作原始数据完整率。')
rows=[]
for case,label in [('nominal','A'),('rotated','B')]:
    with (o/f'fusion_{case}_distances.csv').open(encoding='utf-8-sig') as f:tail=list(csv.DictReader(f))[-1]
    rows.append([label]+[f"{float(tail['fused_slant_'+e+'_m']):,.3f}" for e in ['12','13','23']])
table(['案例','末帧201—202/m','末帧201—203/m','末帧202—203/m'],rows)
p('本组静止场景下的公里量级边长足以判定当前条件试算失败。原始采样率的30秒对照也出现数十米间距，表明200Hz重采样无法单独解释全部异常。现阶段不宜据此声称IMU提高了协同定位性能，也不能将失败归因于某一个传感器或单一初始化参数。')
fig('03_imu_uwb_conditional_replay','图3　完整时段的融合间距与被接受测距次数。左列采用对数刻度完整保留发散值；右列按10秒分箱，末段不足10秒。')
table(['30秒排查对照','201—202末值/m','201—203末值/m','202—203末值/m'],[
 [label]+[f'{x:.6f}' for x in c[key]['final_distance_m']]
 for key,label in [('raw','实测原始频率IMU＋实测UWB'),('aligned','实测200Hz派生IMU＋实测UWB'),('ideal','理想静止IMU＋实测UWB'),('ideal_imu_constant_ranges','理想静止IMU＋自洽常值UWB')]])
p(f"理想静止IMU＋自洽常值UWB对照的最大位置变化约{c['ideal_imu_constant_ranges']['max_position_change_m']:.2e}米；改用实测UWB后仍可触发明显发散。独立旋转检查也确认三盒初始化后的平均比力沿正Z轴，陀螺零偏与10秒原始均值一致。这些结果支持继续核查联合滤波的测距更新、误差状态注入、协方差及门禁行为；它们尚不足以确定单一根因。理想数据对照仅用于接口排查。")

h('6. 与GNSS比较的统一样本统计')
p('排除10秒初始化区间，并要求两组融合都能在GNSS时刻±100毫秒内匹配，得到567个共同评价时刻。以下为到留出GNSS三维斜距的差值RMS，单位米；发散值全部保留。这一指标同时包含GNSS自身误差与跨参考点差异。')
table(['方法','201—202','201—203','202—203'],[
 [label]+[f"{s['gnss_difference_metrics'][key][e]['rms']:,.3f}" for e in ['12','13','23']]
 for key,label in [('uwb','纯UWB'),('nominal_ins_slant','纯惯导：案例A初值'),('nominal_fusion_slant','IMU＋UWB：案例A'),('rotated_fusion_slant','IMU＋UWB：案例B')]])
p('这567个共同样本与第2节575个样本的统计口径不同。案例A的201—203一边虽保持接近UWB量级，其余两边已失去可用性；单条距离接近也无法证明三维位置、航向或整个系统收敛。')

h('7. 激光、相机与其他传感器的接入条件')
table(['传感器','已核实内容','形成有效对照仍需解决'],[
 ['Livox激光','三盒均记录PointCloud2，抽样消息含x/y/z/intensity/tag/line/timestamp，point_step=26；201约96点，202/203约19968点。','核实逐点时间单位、扫描组织方式与IMU外参。203内置IMU约33.63Hz、最大间隔0.834秒，点云最大间隔约0.700秒。'],
 ['FAST-LIO现有代码','本机存在FAST_LIO_ROS2源代码，也有MID360的PointCloud2处理函数。当前mid360配置模板选择的类型会订阅CustomMsg。','需针对实际话题核对类型、时戳与配置，并验证外参；模板数值尚未得到本组三盒实测标定支持。'],
 ['相机','201/202前两路约20Hz；原包为压缩JPEG，未见CameraInfo或现成里程计话题。203未安装相机。','核实相机内参、畸变、双目关系、相机—IMU外参及时间偏移，再验证视觉/惯性前端。第三路按已知稀疏状态处理。'],
 ['融合接口','现有SDK对原始点云/图像入口的校验不能直接产生LIO/VIO位姿约束。','完成并验证真实前端输出及其协方差、坐标与时间定义后，才能评价其协同融合增益。']])
p('本组静止数据可以检查启动、静态稳定性和异常门禁；运动轨迹误差、动态同步以及传感器互补收益仍需运动数据和独立参考验证。')

h('8. 后续排查顺序')
table(['优先级','具体对象','验收依据'],[
 ['1','联合惯导滤波对实测UWB的响应','固定输入复现首次异常；核对测距雅可比、状态注入、协方差、质量门禁；定位失败后补充回归对照。'],
 ['2','输出质量标志','在测距长期停止被接受和状态明显发散时，能够明确报告降级与约束陈旧，避免持续误报可用。'],
 ['3','GNSS精度链路与安装几何','追踪经纬度数值首次丢失精度的环节，确认定位解状态、天线杆臂及参考点；取得可追溯的独立距离或位置。'],
 ['4','激光/视觉前端','采用核实后的标定与时间定义，先验证各盒静态前端，再做带独立参考的运动回放和协同融合消融。']])

h('9. 可复核结果')
p('主结果：'+link('gnss_comparison.json','GNSS质量与575组边长统计')+'；'+link('multisensor_summary.json','融合与567组统一样本统计')+'；'+link('all_methods_gnss_common_epochs.csv','全部方法共同历元数据')+'。')
p('方法证据：'+link('fusion_input_protocol.json','初始化与派生输入协议')+'；'+link('adapter_controls_results.json','30秒排查对照')+'；'+link('source_snapshot_verification.json','源文件一致性核验')+'。')

body=''.join(parts)
for phrase in ['TODO','TBD','占位','工作区','导出成功','已经同步','不是','而是']:
    assert phrase not in body,phrase
style='''body{margin:0;background:#f4f6f8;color:#17242c;font:16px/1.8 "Microsoft YaHei","Noto Sans CJK SC",sans-serif}main{max-width:1180px;margin:28px auto;padding:38px;background:white}h1{font-size:30px;line-height:1.45}h2{font-size:23px;margin:38px 0 18px;border-bottom:1px solid #d7e0e7;padding-bottom:8px}.subtitle,figcaption{color:#52616d}.finding{background:#fff3e7;border-left:4px solid #c25b0b;padding:18px}.scroll{overflow:auto}table{border-collapse:collapse;width:100%;font-size:14px;margin:20px 0}td,th{border:1px solid #d9e1e6;padding:9px 11px;text-align:left}th{background:#edf3f7}figure{margin:28px 0}img{width:100%;height:auto}figcaption{font-size:14px}a{color:#006a9b}@media(max-width:650px){main{padding:16px;margin:0}h1{font-size:24px}}@media print{body{background:white}main{margin:0;padding:0}h2{break-after:avoid}figure,table{break-inside:avoid}}'''
document='<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>三盒多传感器融合试算与卫导对照</title><style>'+style+'</style></head><body><main>'+body+'</main></body></html>'
dest=o/'三盒多传感器融合与卫导对照_20261203.html'
dest.write_text(document,encoding='utf-8')
print(json.dumps({'report':str(dest),'bytes':dest.stat().st_size,'common_epochs':s['common_gnss_epoch_count']},ensure_ascii=False))
