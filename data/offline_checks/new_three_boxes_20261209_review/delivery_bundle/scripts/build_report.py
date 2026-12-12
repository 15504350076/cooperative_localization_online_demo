import csv,hashlib,html,json,pathlib,shutil,zipfile
from datetime import datetime,timezone,timedelta

O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());R=pathlib.Path(C['root']);D=O/'delivery_bundle';assert not D.exists();D.mkdir()
def load(p):return json.loads(p.read_text())
def h(x):return html.escape(str(x))
def f(x,d=2):return '—' if x is None else f'{x:,.{d}f}'
def pct(x):return '—' if x is None else f'{100*x:.1f}%'
def tm(ns):return datetime.fromtimestamp(ns/1e9,timezone(timedelta(hours=8))).strftime('%H:%M:%S')
def table(headers,rows):return '<table><thead><tr>'+''.join('<th>'+h(x)+'</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table>'
def img(n,caption):return f'<figure><a href="figures/{n}.pdf"><img src="figures/{n}.png" alt="{h(caption)}"></a><figcaption>{h(caption)} 点击图像可查看矢量PDF。</figcaption></figure>'
B={name:{'q':load(O/name/'quality_summary.json'),'s':load(O/name/'evaluation_summary.json'),'p':load(O/name/'phase_summary.json')} for name in C['batches']}
S=load(O/'source_integrity.json');I=load(O/'recording_inventory.json');V=load(O/'rte_variant_summary.json');T=load(O/'rte_summary.json');U=load(O/'supplement_quality.json');F=load(O/'final_source_verification.json')
assert F['ok'] and load(O/'rte_extended_complete.json')['ok'] and len(V['cases'])==3
assert all(x['exit']==0 for x in load(O/'evaluation_complete.json'))
for a in B.values():assert 'wall_s' in a['q']
labels={'A_1051':'A 上午','B_1439':'B 下午第一轮','C_1612':'C 下午第二轮'}
all_imu=sum(x['streams']['imu']['count'] for a in B.values() for x in a['q']['boxes'].values());all_gnss=sum(x['gnss']['count'] for a in B.values() for x in a['q']['boxes'].values())
rows=[]
for name,a in B.items():
    s=a['s'];g=s['formation_reference201'];motion=next(p for p in a['p']['phases'] if p['name']=='motion_envelope')
    rows.append([labels[name],tm(s['common_start_ns'])+'—'+tm(s['common_end_ns']),f(s['common_span_s']/60),f(max(x['max_distance_from_own_first_m'] for x in s['gnss_tracks'].values()),1),pct(g['valid_fraction_of_observed']),pct(motion['valid_fraction_of_observed'])])
parts=['<h1>2026年12月9日三盒数据分析</h1>','<p class="subtitle">IMU连续性 · 三边测距覆盖 · 卫导一致性 · RTE条件试算<br>全部时刻为 UTC+8。</p>',f'<p>本批包含三轮正式长包，合计 <strong>{all_imu:,}</strong> 条本机IMU、<strong>{all_gnss:,}</strong> 条本机GNSS消息。三盒在三轮中均无IMU消息头回退及超过20毫秒的断档；最大间隔为4—8毫秒。后两轮203没有录到任何UWB消息，201、202仍提供三条无向车间边。</p>',table(['轮次','三盒共同区间','共同分钟','最大离起点距离/米','三边几何有效覆盖','运动包络内覆盖'],rows),'<p class="note">几何覆盖的分母为参考201包内已观测轮次簇；完全未观测的轮次无法从这些包中计数。GNSS距离与轨迹用于传感器一致性对照，未建立独立高精度真值。</p>']
parts+=['<h2>1. 数据范围与完整性</h2>',f'<p>对全部50个12月9日采集目录建立了{S["count"]}项本地SHA256记录，共{S["bytes"]:,}字节；分析结束后逐项重新计算，哈希、文件大小及修改时间均保持一致。25个录包目录共49个SQLite数据库，quick_check均通过。三轮正式长包的18个数据库均有元数据，消息数量与metadata.yaml一致。</p>','<p>另外三盒各有一份10:27附近的异常中止包，六个数据库缺少metadata.yaml，采集记录记有SQLite锁错误及异常退出。这些文件保留为异常样本，未混入正式三轮统计。短测和提前停止的5分钟包列入目录清单。当前未找到独立的盒端传输哈希清单，因此本地哈希记录不构成跨设备传输校验。</p>']
rows=[]
for name,a in B.items():
    for box,x in a['q']['boxes'].items():
        m=x['streams']['imu'];rows.append([labels[name],box,f(m['count'],0),f(m['rate_hz'],2),f(m['max_gap_s']*1000,3),str(m['backwards']),str(m['gaps_over_20ms']),f(x['gnss']['count'],0),f(x['own_uwb_count'],0)])
parts+=['<h2>2. IMU及测距记录质量</h2>',table(['轮次','盒号','IMU条数','实际Hz','最大间隔/ms','回退','超过20ms','本机GNSS','本机UWB'],rows),'<p>IMU仅使用原始角速度、比力与Header时间，按工程约定将FRD转换为FLU；未把AHRS姿态、位置或速度当量测。每盒每轮76个样本用ROS正式反序列化交叉核对，九组共684个样本匹配。九组IMU原始量均为有限值。B轮201约959Hz，间隔上限6ms，说明数量偏少主要呈分散的小间隔缺记录；本轮未出现上批203的长时间空档。单批表现不能证明故障已永久消除。</p>','<p>B、C两轮203包的UWB均为零，201和202包中也没有3→1、3→2消息。1→3与2→3仍有记录，三条无向边可以组成三角形。当前证据定位到“来源3消息未记录到”的现象；设备端发布、传输与订阅的具体原因尚未查明。</p>',img('03_sampling_geometry','灰色区间为GNSS判定的运动包络。IMU曲线仅采用共同区间内完整Header秒，避免把录包首末的不足一秒计数画成断流；右侧每10秒计算一次有效解占已观测轮次簇的比例。')]
parts+=['<h2>3. 卫导记录及坐标、时间口径</h2>',img('01_gnss_tracks','每轮以本轮201首个有效WGS84位置为ENU原点，三盒统一转换。上排保持平面等比例；下排为离各盒共同区间起点的水平距离。'),'<p>三盒GNSS按Header数值匹配，主门限为三盒最大时间跨度200ms。50/200/500ms三种门限分别得到相同数量的有效三盒历元，A/B/C为3567、5085、4476；实际最大Header跨度约10.33、9.80及8.95ms。该结果说明消息头接近，尚未测定跨设备物理同步精度。车辆实际运动与静止阶段使用“任一盒5秒内水平变化至少3米”的首末包络描述，包络内可包含中途停车；GNSS跳点也可能影响边界。</p>','<p>有效位置的经纬高均落在float32可表示的数值上，尽管ROS字段声明为float64；在本场地经纬度附近，纬度、经度的可见量化间隔约0.42米、0.70米。量化发生于哪一层尚未定位。大部分status为0，A轮203有1条status=-1且位置NaN；203另有协方差NaN记录，A/B各4/2条，其中A的4条包含该无定位消息。协方差类型标记为已知仍需检查有限性。当前数据没有原始GGA固定解证据，不能据此宣称RTK厘米级真值。</p>']
# Calculate the actual maximum, rather than relying on rounded prose.
parts[-2]=parts[-2].replace('9.80',f(B['B_1439']['s']['gnss_spans_ms']['max'],2))
rows=[]
for name,a in B.items():
    for link,x in a['s']['directional_consistency'].items():rows.append([labels[name],f'{200+int(link[0])}→{200+int(link[1])}',f(x['matched'],0),pct(x['coverage']),f(x['difference']['mean']),f(x['difference']['rms']),f(x['difference']['abs_p95'])])
parts+=['<h2>4. UWB与GNSS的距离一致性</h2>','<p>使用WGS84椭球坐标转换的三维ENU斜距；每个三盒GNSS历元与每条有向UWB边取最近记录，时间差不超过100ms，仅要求距离为有限正数。原始大值保留。GNSS未输入以下RTE估计器。未测量天线与IMU/UWB的安装偏移，因此距离差包含传感器误差、杆臂、高度、时延等共同影响。</p>',table(['轮次','有向边','配对数','历元覆盖','差均值/米','差RMS/米','绝对差P95/米'],rows),'<p class="note">B轮2→3于14:58:52.094记录655.3499756米，同期GNSS斜距8.46895米。201与202库中该消息的Header、rolling=15056及序列化字节完全相同，确认大值已经存在于原始消息。消息没有质量/无效标志字段。655.35接近65535/100，无效码或满量程值的解释仍需厂商协议确认。</p>','<p>B轮2→3原始5005个配对的RMS为9.288米；仅在明确标注的敏感性计算中排除这一条≥100米测距后，5004个配对RMS为1.633米，绝对差P95约3.588米。该计算没有改写原始数据。主统计与敏感性统计同时保留，避免通过删点制造精度结论。C轮2→3用GNSS水平距离对照时RMS约1.030米，用三维斜距时约1.774米，显示高度处理会显著影响数字。</p>',img('02_range_consistency','示出三条正向边的全部GNSS配对差值。纵轴在±3米内线性，外侧采用对称对数，655.35米测距产生的极端差值保留可见；完整双向统计在表格与CSV中。')]
rows=[]
for name,a in B.items():
    g=a['s']['formation_reference201'];p=next(p for p in a['p']['phases'] if p['name']=='motion_envelope');rows.append([labels[name],f(g['clusters'],0),f(g['complete_within_10ms'],0),f(g['valid'],0),pct(g['valid_fraction_of_observed']),pct(p['valid_fraction_of_observed']),f(g['valid_rate_hz'],2),f(g['max_valid_output_gap_s'],3)])
parts+=['<h2>5. 纯UWB三角几何</h2>',table(['轮次','已观测轮次簇','10ms正值三边齐','有效几何解','有效比例','运动包络比例','有效解/秒','最长有效解间隔/秒'],rows),'<p>实际调用当前源码构建的公开SDK函数zju_coop_solve_three_node_formation。相同rolling按超过100ms的间隔拆簇；在每簇中选择最早的10ms三边齐窗口，每方向取第一值，双向都有记录时对该边等权平均。已观测簇分母包含零值/无效距离。SDK保留三角不等式及最小高度检查，未用GNSS替换任何缺边。</p>','<p>输出采用201为原点、202沿正X、203在正Y侧的内禀坐标；没有共同初始航向，不能直接当作固定北向地图轨迹。上述为SDK离线几何与供数覆盖分析，未复现ROS/DDS在线到达过程。C轮有效输出最大间隔约5.31秒；三边同期供应与几何拒绝应与成功帧同时评价。</p>']
parts+=['<h2>6. 现有算法入口及RTE试算条件</h2>',table(['路径','本批输入与前提','本轮评价范围'],[['纯UWB','三个距离边；三角形局部坐标','三轮共同区间全量SDK几何'],['局部惯导→RTE','原始IMU+UWB；每盒独立局部原点/航向；10秒静态初始化','原入口六段回放；1米门槛条件试算及两段10分钟延长'],['公共ENU的IMU+UWB联合滤波','需要共同坐标初值、航向及安装关系','入口已核对；这些参数尚无测量值，本轮未另作该路径性能结论'],['VIO/LIO/视觉或雷达融合','需要同期图像/点云及标定','本批仅录IMU/UWB/GNSS，没有可回放的同期图像/点云'],['GNSS及GNSS派生边入口','可用作卫导参考或另一输入模式','本次保留GNSS作选择片段和一致性对照']]),'<p>RTE通过各盒独立局部惯导估计坐标系变换，不要求提供三盒共同初始航向。此次沿用公开评估器：零初始局部位置、速度及偏航，原始IMU静态初始化滚转/俯仰及陀螺零偏；零杆臂、相同原点高度、默认噪声，UWB标准差假设0.1米；5秒窗、每边128样本、200ms解算间隔。收包时间采用Header的零延迟模型，未复现真实在线延迟。以上未测初值均为试算假设。</p>','<p>每轮首先跑共同区间起始60秒；另跑GNSS运动包络前30秒至后120秒的150秒片段，均从该片段重新初始化。三组片段选择与RTE输出无关；初始10秒GNSS水平范围另存，静态IMU低方差也不能单独证明零速度。C轮203在该150秒片段未通过静态初始化，其他盒就绪时仍只有一条活跃边。</p>']
rows=[]
for name,v in T['cases'].items():rows.append([h(name),f(v['duration_s'],0),str(v['ready_rows']),h('；'.join(f'{k}:{n}' for k,n in v['status_counts'].items())),h(' / '.join('未就绪' if x['first_ready_s'] is None else f(x['first_ready_s'],2)+'秒' for x in v['locals'].values()))])
parts+=[table(['原入口片段','秒','READY帧','状态数量','201/202/203首次局部就绪'],rows),'<p>原评估入口把初始化运动门槛设为10米。源码has_initialization_motion计算最近5秒局部轨迹的平面包围框对角线，并取三盒最大值；该门槛为入口策略，公开SDK默认值为0米。A轮150秒片段的50ms快照重建最大5秒跨度约6.41米，低于门槛。为检验影响，仅在独立评估副本把10米改成1米，其他参数及输入字节保持相同；原源码及现场配置未修改。</p>']
rows=[]
for name,v in V['cases'].items():
    metrics=v['gnss_metrics'];vals='—' if not metrics else ' / '.join(f(metrics[e]['horizontal_difference']['rms']) for e in ['12','13','23'])
    rows.append([h(name),f(v['duration_s'],0),pct(v['ready_fraction']),f(v['first_ready_s']),f(v['last_ready_s']),f(v['gnss_matches'],0),vals])
parts+=['<h2>7. 单参数对照与持续性检查</h2>',table(['1米门槛片段','秒','READY占快照比例','首次READY/秒','末次READY/秒','GNSS配对','三边水平距离差RMS/米'],rows),'<p>READY占比按输入时段内20Hz快照计算，末尾超出输入1秒的探测行排除；时段、逐帧状态及连续READY区间均保留。只对READY且有状态时间戳的输出做GNSS配对，最近状态时间差不超过100ms，不把重复状态时间当成新估计。三个数字依次对应201—202、201—203、202—203。</p>','<p>同一A轮150秒输入的门槛对照从READY=0变为有有效输出，证明入口门槛影响本片段能否开始估计。两段600秒回放用于检查该现象能否持续，全部结果如表所列。READY、内部UWB拟合残差和对GNSS的距离差分别报告；内部残差小不能直接换算为外部定位精度。尚未做全程RTE回放及独立真值精度评价。</p>',img('04_rte_persistence','固定1米初始化门槛的两个600秒条件回放。上排为逐帧READY状态；下排只显示有效RTE状态与GNSS的水平边长差，空缺时段没有可评价的有效输出。')]
ext=[V['cases'][b+'_transition_600s_gate1'] for b in ['A_1051','B_1439']]
parts.append('<p class="note">两段10分钟试算均在早期有效输出后转入STALE，后续持续输入的测距被大量拒绝。A/B末次READY分别位于片段第'+f(ext[0]['last_ready_s'])+'秒和第'+f(ext[1]['last_ready_s'])+'秒。状态丢失期间各盒局部惯导仍就绪且无fault，接受测距计数停滞、拒绝计数增加。源码对已初始化后的预测距离采用1米创新门限，并在有效边失去新鲜度/连通性时标STALE。快照预测边长与原始测距的差持续扩大，与门限拒绝现象一致；所有逐包拒绝细项尚未逐项标注。B轮655.35米异常到来前该段已处于STALE，不能把失效单独归因于该值。</p>')
parts.append('<p class="note">READY状态还存在外部一致性问题：B轮片段第102秒，SDK仍报READY、仅两条活跃边、内部拟合RMS约0.157米；输出202—203间距25.360米，同期原始2→3测距约5.09—5.16米，GNSS水平距离2.987米、斜距4.429米。该例由原始记录及逐帧结果直接核对。内部拟合使用已接纳的量测集合，拒绝第三边后，两条剩余活跃边仍可维持本例的READY。因此READY覆盖与内部残差需要同时接受全部原始边的一致性检查，不能据其数值认定结果可靠。</p>')
parts+=['<h2>8. 本批可支持的结论及下一步</h2>','<ol><li>三轮IMU连续性相较上批明显改善；本批三盒均无长空档。B轮201的约959Hz记录应保留为独立现象继续观察。</li><li>B、C轮来源3测距缺失，三条无向边仍可供201端离线几何和RTE使用。先核查来源3发布/传输/订阅的实际记录，再判断设备故障。</li><li>655.35米原始值需要厂商协议解释与量测质量标志。保留异常、建立独立可追溯筛选，并同时报告筛选覆盖与原始结果。</li><li>RTE原入口的5秒/10米运动门槛会阻止A轮片段初始化；1米条件对照已得到有效状态，持续性与GNSS一致性以实测表格为限。第三轮片段先解决203静态初始化条件。局部惯导在GNSS基本静止的60秒段仍有约1—7米水平漂移，传感器连续出数还需配合惯导误差和静止约束验证。</li><li>后续绝对精度或方法优劣比较，需要明确GNSS解状态/真值等级、杆臂与安装方向、高度模型及物理时间对应。当前报告保留距离一致性与条件试算边界。</li></ol>']
links=[('原始文件本地哈希与大小','source_integrity.json'),('录包目录及数据库检查','recording_inventory.json'),('分析后原始文件及源码核验','final_source_verification.json'),('全部原入口RTE片段条件','rte_protocol.json'),('原入口逐段状态','rte_summary.json'),('单参数对照条件','gate1_protocol.json'),('延长回放条件','rte_extended_protocol.json'),('条件试算及卫导对照统计','rte_variant_summary.json'),('RTE运动门槛与STALE诊断','rte_diagnosis.json'),('READY与原始未接纳边的一致性核查','ready_quality_audit.json'),('655.35米原始字节与敏感性计算','supplement_quality.json')]
parts+=['<h2>附录：数据口径与逐项证据</h2>','<ul>'+''.join(f'<li><a href="evidence/{p}">{h(label)}</a></li>' for label,p in links)+'</ul>','<p>各轮逐条CSV与JSON位于同名数据目录，图像另有PNG、灰度PNG、PDF及SVG。原始包、原序与时间戳保留。重现步骤和算法输入假设见<a href="reproduction.md">重现说明</a>。</p>']
body='\n'.join(parts)
for banned in ['不是','而是','正在生成','等待运行','TODO','待完成']:assert banned not in body,banned
css='body{font-family:"Microsoft YaHei","Noto Sans CJK SC",sans-serif;color:#202c39;background:#fff;max-width:1250px;margin:40px auto;padding:0 30px;line-height:1.75}h1{font-size:32px;color:#143d59}h2{margin-top:42px;border-bottom:2px solid #dce7ee;padding-bottom:6px}p{margin:15px 0}.subtitle{color:#526879}.note{border-left:4px solid #20668c;background:#f2f7fa;padding:14px 20px}table{border-collapse:collapse;width:100%;font-size:14px;margin:22px 0}th,td{border:1px solid #dbe2e7;padding:8px 10px;text-align:left;vertical-align:top}th{background:#edf3f7}tr:nth-child(even){background:#fafcfd}img{width:100%;height:auto}figure{margin:28px 0}figcaption{font-size:14px;color:#526879}a{color:#17608b}li{margin:10px 0}@media print{body{max-width:none;margin:0;padding:0}h2{break-after:avoid}figure,table{break-inside:avoid}}'
(D/'三盒数据分析_20261209.html').write_text('<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>三盒数据分析20261209</title><style>'+css+'</style></head><body>'+body+'</body></html>',encoding='utf-8')
shutil.copytree(O/'figures',D/'figures');(D/'evidence').mkdir();(D/'scripts').mkdir()
for _,name in links:shutil.copy2(O/name,D/'evidence'/name)
for name in ['config.json','build_complete.json','algorithm_source_snapshot.json','source_before.json','rte_run_results.json','rte_extended_run_results.json','gate1_run_result.json','raw_uwb_over100m.csv','figure_font_checks.json','figure_file_checks.log']:
    shutil.copy2(O/name,D/'evidence'/name)
for name in C['batches']:
    dst=D/name;dst.mkdir()
    for p in (O/name).iterdir():
        if p.is_file() and p.suffix in ['.csv','.json']:shutil.copy2(p,dst/p.name)
for p in O.glob('*output.csv'):shutil.copy2(p,D/'evidence'/p.name)
for p in O.glob('*gnss_comparison.csv'):shutil.copy2(p,D/'evidence'/p.name)
for p in O.glob('*.py'):shutil.copy2(p,D/'scripts'/p.name)
shutil.copy2(R/'tools/evaluate_rte.cpp',D/'scripts/evaluate_rte_baseline.cpp');shutil.copy2(O/'evaluate_rte_gate1.cpp',D/'scripts/evaluate_rte_gate1.cpp')
for name in ['build_2.log','build_3.log','build_4.log']:shutil.copy2(O/name,D/'evidence'/name)
text='''# 20261209三盒数据分析重现说明

原始数据与输入目录由evidence/config.json指定。正式三轮与短测/异常包分别列入evidence/recording_inventory.json。

算法源码和消息定义来自原Ubuntu工程，哈希见algorithm_source_snapshot.json及source_before.json。SDK在独立目录以Release构建，三个自检通过。纯UWB调用公开SDK，未模拟DDS到达过程。ROS自定义消息解码需加载原工程three-box-analysis的ROS环境。

执行顺序：audit_controller.py（本地哈希/SQLite及原始IMU解码）、evaluate_main.py与geometry_and_phases.py（每轮）、supplement_quality.py、rte_batch_controller.py、summarize_rte.py。单参数副本evaluate_rte_gate1.cpp仅将10m门槛改为1m；rte_extended_controller.py固定此值，将A/B片段延至600s；summarize_variants.py统计READY覆盖及卫导边长对照。rte_protocol.json、gate1_protocol.json、rte_extended_protocol.json给出片段边界、输入计数与假设。

输入中的IMU仅含时间、角速度与比力，FRD转FLU；GNSS只作片段选择及留出对照。局部初始航向独立置零，速度置零，高度相等、杆臂为零为未测假设。原始IMU二进制和RTE输入CSV保留在Ubuntu分析目录，其体积较大，未重复收入交付压缩包；可依脚本从原包生成。CSV/JSON逐项统计均收入本包，GNSS协方差NaN保留，未填零。

所有指标按报告所列口径解释：距离一致性不等于绝对位置真值误差，READY状态不等于全程可用；内部UWB拟合残差不等于外部定位精度。
'''
(D/'reproduction.md').write_text(text,encoding='utf-8')
manifest=[]
for p in sorted(D.rglob('*')):
    if p.is_file():manifest.append({'path':str(p.relative_to(D)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(D/'manifest.json').write_text(json.dumps({'files':manifest,'count':len(manifest)},ensure_ascii=False,indent=2))
z=O/'三盒数据分析_20261209.zip'
with zipfile.ZipFile(z,'x',zipfile.ZIP_DEFLATED) as archive:
    for p in sorted(D.rglob('*')):
        if p.is_file():archive.write(p,str(p.relative_to(D)))
result={'manifest_files':len(manifest),'zip_entries':len(manifest)+1,'zip_bytes':z.stat().st_size,'zip_sha256':hashlib.sha256(z.read_bytes()).hexdigest(),'total_main_imu':all_imu,'total_own_gnss':all_gnss}
(O/'delivery_summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
