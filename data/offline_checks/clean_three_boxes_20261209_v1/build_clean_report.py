import csv,hashlib,html,json,pathlib,shutil,zipfile
from collections import Counter
O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());D=O/'delivery_bundle';assert not D.exists();D.mkdir();V=json.loads((O/'original_copy_verification.json').read_text());assert V['ok'];M=json.loads((O/'copy_manifest.json').read_text());S=json.loads((O/'before_after_summary.json').read_text());F=json.loads((O/'candidate_summary.json').read_text());labels={'A_1051':'A 上午','B_1439':'B 下午第一轮','C_1612':'C 下午第二轮'}
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def h(x):return html.escape(str(x))
def n(x,d=3):return '—' if x is None else f'{x:,.{d}f}'
def table(head,rows):return '<table><tr>'+''.join('<th>'+h(x)+'</th>' for x in head)+'</tr>'+''.join('<tr>'+''.join('<td>'+h(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</table>'
removed=read(O/'removed_messages.csv');counts=Counter(x['reason'] for x in removed);unique=Counter()
for reason in counts:unique[reason]=len(set((x['topic'],x['header_ns'],x['serialized_sha256']) for x in removed if x['reason']==reason))
parts=['<h1>20261209三盒数据：副本保守清理与复测</h1>',f'<p>已建立三轮、三盒共18个独立rosbag数据库副本。实际数据副本保存在Ubuntu：</p><pre>{h(C["copy_root"])}</pre>',f'<p>共剔除<strong>{M["deleted_message_instances"]}</strong>条录包消息记录，对应<strong>{M["unique_deleted_events"]}</strong>个跨盒去重事件；按话题、Header时间和序列化消息内容去重；该计数没有假设统计独立性。同一事件被多个盒子录到时，每份副本单独处理。全部原包保持原样，{V["original_files_rehashed"]}项原始文件的SHA256、大小和修改时间与处理前一致。</p>','<h2>1. 已执行规则</h2>',table(['规则','副本中剔除的消息数','跨盒去重事件数','依据'],[['非正或非有限UWB距离',counts['UWB_NONFINITE_OR_NONPOSITIVE'],unique['UWB_NONFINITE_OR_NONPOSITIVE'],'不能作为有效物理测距'],['已核实655.35米事件',counts['CONFIRMED_65535CM_EVENT'],unique['CONFIRMED_65535CM_EVENT'],'仅处理2→3、rolling15056、指定Header的已核实孤立事件；未使用通用100米截断'],['GNSS无定位或位置无效',counts['GNSS_INVALID_FIX_OR_POSITION'],unique['GNSS_INVALID_FIX_OR_POSITION'],'status<0、非有限坐标或越出经纬度定义域']]),'<p>所有保留消息的序列化字节、Header、录包时间与相对顺序均保持。未插值、平滑或重新定时。九个IMU数据库及其元数据与原包字节完全一致，包含39,478,149条IMU消息。UWB/GNSS数据库保留消息的完整流摘要与原包排除清单后的摘要一致，metadata.yaml同步更新为实际消息数量和时间范围。</p>',f'<p>GNSS位置有效但协方差含NaN的<strong>{M["retained_covariance_flag_instances"]}</strong>条消息记录（{M["unique_covariance_flag_events"]}个跨盒去重事件）原值保留并标记。这些协方差不能直接用作滤波权重，未用零或任意小方差替代。</p>','<figure><a href="figures/confirmed_event.pdf"><img src="figures/confirmed_event.png"></a><figcaption>同一条原始2→3测距流。上下纵轴范围不同，均为线性坐标；下图保留了其他样本的原始数值和时间。图中无连线插值。</figcaption></figure>','<h2>2. 距离一致性处理前后</h2>','<p>沿用原分析的WGS84三维GNSS斜距、三盒200ms匹配门限与UWB最近记录100ms门限。剔除无效值后重新选择最近有效记录，配对数量可能变化；表中同时报告相同GNSS历元交集的对照。GNSS未作为外点剔除阈值，以下为距离一致性指标。</p>']
rows=[]
for batch,b in S['batches'].items():
    for edge,v in b['directional'].items():rows.append([labels[batch],f'{200+int(edge[0])}→{200+int(edge[1])}',v['before_all']['n'],v['clean_all']['n'],n(v['before_all']['rms_m']),n(v['clean_all']['rms_m']),v['paired_before']['n'],n(v['paired_before']['rms_m'])+' → '+n(v['paired_clean']['rms_m'])])
parts.append(table(['轮次','有向边','原配对数','副本配对数','原RMS/米','副本RMS/米','同历元数','同历元RMS/米'],rows))
rows=[]
for batch,b in S['batches'].items():
    a,c=b['geometry_before'],b['geometry_clean'];rows.append([labels[batch],str(a['valid'])+' → '+str(c['valid']),str(a['clusters'])+' → '+str(c['clusters']),n(100*a['valid']/a['clusters'],2)+'% → '+n(100*c['valid']/c['clusters'],2)+'%',n(100*b['clean_valid_fraction_using_original_observed_denominator'],2)+'%'])
parts+=['<h2>3. 三边几何覆盖</h2>',table(['轮次','有效解数：原→副本','已观测簇数：原→副本','各自簇数分母的有效比例','副本有效数/原簇数'],rows),'<p>原记录中完全由无效距离构成的簇可能随剔除而消失，因此另保留原已观测簇分母。分母变化不能单独说明定位算法改善；三角不等式失败的记录继续保留，由原SDK按原规则拒绝。没有缺边补值。</p>','<h2>4. 相同RTE参数的复测</h2>','<p>复用原分析同一可执行程序、两个相同600秒区间、1米初始化运动门槛及其他全部初值/噪声参数。只根据副本中保留的测距事件过滤输入；每条IMU输入行原样保留并核对流摘要。原10米门槛基线及原分析结论保持。GNSS只作有效状态的留出一致性对照。</p>']
rows=[]
for name,r in S['rte'].items():
    a,c=r['before'],r['clean'];rows.append([labels['A_1051' if name.startswith('A_') else 'B_1439'],r['removed_input_range_rows'],n(100*a['ready_fraction'],2)+'% → '+n(100*c['ready_fraction'],2)+'%',n(a['last_ready_s'])+' → '+n(c['last_ready_s']),str(a['status_counts'].get('STALE',0))+' → '+str(c['status_counts'].get('STALE',0)),r['different_status_aligned_snapshots']])
parts.append(table(['片段','减少测距输入数','READY比例：原→副本','末次READY秒：原→副本','STALE帧数：原→副本','2ms内配对状态变化数'],rows))
parts+=['<p>失效时段不计定位误差。READY帧仍需核对全部原始边；约5.1米的有效原始测距保留，原分析中25.36米属于RTE输出冲突。清理副本没有按估计器预测删除不一致的有效原始量测。处理后的逐帧状态、GNSS边长差及READY与原始边的一致性审计另附。</p>','<h2>5. 保留待核的候选值</h2>',f'<p>UWB另标记{F["uwb_candidate_count"]}条短时尖峰候选记录，仅供人工复核，未剔除。描述性规则为：前后各0.5秒、两侧各至少3条记录，两侧中位数相差不超过1米，中心值偏离邻域中位数超过max(3米,6×1.4826MAD)。该规则未使用GNSS或RTE结果作为真值。</p>',f'<p>IMU另标记{F["imu_threshold_flag_count"]}条加速度模长大于5g或角速度模长大于3rad/s的记录，全部保留。这里的阈值用于筛查，未确认为硬件量程或错误标签；机械冲击也可能产生真实大值。标记表中的向量沿用原分析的FLU分量，副本中的原始IMU消息保持原样。</p>']
examples=read(O/'uwb_review_candidates.csv');examples.sort(key=lambda x:abs(float(x['distance_m'])-float(x['median_neighbors_m'])),reverse=True)
parts.append(table(['候选记录轮次','有向边','原值/米','邻域中位数/米','前侧/后侧中位数/米','本版处理'],[[labels[x['batch']],f'{200+int(x["src"])}→{200+int(x["dst"])}',n(float(x['distance_m'])),n(float(x['median_neighbors_m'])),n(float(x['before_median_m']))+' / '+n(float(x['after_median_m'])),'保留、列入复核'] for x in examples[:4]]))
parts.append('<h2>6. 副本位置与可追溯证据</h2>')
rows=[]
for batch,boxes in C['batches'].items():
    for box,path in boxes.items():rows.append([labels[batch],box,path])
parts.append(table(['轮次','盒号','副本目录，内含imu_camera及uwb_gnss两个bag'],rows))
links=[('逐条剔除清单及原始序列化字节','removed_messages.csv'),('保留的GNSS协方差异常','retained_gnss_flags.csv'),('保留的UWB尖峰候选','uwb_review_candidates.csv'),('保留的IMU大值标记','imu_threshold_flags.csv'),('副本及原包哈希、数量与规则','copy_manifest.json'),('原包及副本最终核验','original_copy_verification.json'),('处理前后统计','before_after_summary.json'),('RTE逐段条件及输入摘要','clean_replay_protocol.json'),('清理后RTE及卫导对照','rte_clean_summary.json'),('清理后READY与原始边核查','ready_quality_audit.json')]
parts.append('<ul>'+''.join('<li><a href="evidence/'+name+'">'+h(label)+'</a></li>' for label,name in links)+'</ul><p>本压缩包包含报告、处理后的UWB/GNSS逐条CSV、审计清单、算法输出与脚本。18个实际rosbag副本留在上述Ubuntu路径，未把大体积原始/副本数据库重复收入压缩包。</p>')
body='\n'.join(parts)
for banned in ['不是','而是','TODO','待完成']:assert banned not in body
css='body{font-family:"Microsoft YaHei",sans-serif;color:#203044;max-width:1250px;margin:35px auto;padding:0 25px;line-height:1.75}h1,h2{color:#184764}h2{margin-top:35px;border-bottom:1px solid #b9ccd7;padding-bottom:6px}table{border-collapse:collapse;width:100%;font-size:13px;margin:20px 0}th,td{border:1px solid #d5dfe5;padding:8px;text-align:left;vertical-align:top;overflow-wrap:anywhere}th{background:#eef4f8}tr:nth-child(even){background:#fbfcfd}img{width:100%;height:auto}figure{margin:28px 0}figcaption{font-size:13px;color:#536575}pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#f2f6f9;padding:15px}a{color:#17608b}'
(D/'三盒数据副本清理与复测_20261209.html').write_text('<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><style>'+css+'</style><title>三盒数据副本清理与复测</title></head><body>'+body+'</body></html>',encoding='utf-8')
shutil.copytree(O/'figures',D/'figures');(D/'evidence').mkdir();(D/'scripts').mkdir()
for label,name in links:shutil.copy2(O/name,D/'evidence'/name)
for name in ['config.json','cleaning_rules.json','candidate_summary.json','copy_complete.json','clean_replay_results.json','figure_checks.json','rosbag_info_verification.json','replay_input_verification.json']:shutil.copy2(O/name,D/'evidence'/name)
for batch in C['batches']:
    out=D/batch;out.mkdir()
    for p in (O/batch).iterdir():
        if p.is_file() and p.suffix in ['.csv','.json']:shutil.copy2(p,out/p.name)
for p in O.glob('*_output.csv'):shutil.copy2(p,D/'evidence'/p.name)
for p in O.glob('*gnss_comparison.csv'):shutil.copy2(p,D/'evidence'/p.name)
for p in O.glob('*.py'):shutil.copy2(p,D/'scripts'/p.name)
manifest=[{'path':str(p.relative_to(D)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in sorted(D.rglob('*')) if p.is_file()];(D/'manifest.json').write_text(json.dumps({'files':manifest,'count':len(manifest)},ensure_ascii=False,indent=2))
z=O/'三盒数据副本清理与复测_20261209.zip'
with zipfile.ZipFile(z,'x',zipfile.ZIP_DEFLATED) as archive:
    for p in sorted(D.rglob('*')):
        if p.is_file():archive.write(p,str(p.relative_to(D)))
(O/'delivery_summary.json').write_text(json.dumps({'manifest_files':len(manifest),'zip_bytes':z.stat().st_size,'zip_sha256':hashlib.sha256(z.read_bytes()).hexdigest(),'copy_root':C['copy_root'],'deleted_instances':M['deleted_message_instances'],'unique_deleted_events':M['unique_deleted_events']},ensure_ascii=False,indent=2))

