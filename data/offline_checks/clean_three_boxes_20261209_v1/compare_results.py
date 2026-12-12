import csv,json,pathlib
from collections import Counter
import numpy as np
O=pathlib.Path(__file__).parent;R=pathlib.Path(json.loads((O/'config.json').read_text())['root']);B=R/'data/offline_checks/new_three_boxes_20261209_review';C=json.loads((O/'config.json').read_text());result={'batches':{},'rte':{}}
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def stats(x):
    a=np.asarray(x,float)
    return {'n':len(a),'rms_m':float(np.sqrt(np.mean(a*a))),'mean_m':float(a.mean()),'abs_p95_m':float(np.quantile(abs(a),.95))} if len(a) else {'n':0}
for batch in C['batches']:
    before=json.loads((B/batch/'evaluation_summary.json').read_text());after=json.loads((O/batch/'evaluation_summary.json').read_text());assert before['common_start_ns']==after['common_start_ns'] and before['common_end_ns']==after['common_end_ns']
    old=read(B/batch/'uwb_gnss_consistency.csv');new=read(O/batch/'uwb_gnss_consistency.csv');row={'directional':{},'geometry_before':before['formation_reference201'],'geometry_clean':after['formation_reference201']}
    for link in before['directional_consistency']:
        a={int(x['header_ns']):x for x in old if x['src']+x['dst']==link};b={int(x['header_ns']):x for x in new if x['src']+x['dst']==link};same=sorted(a.keys()&b.keys());row['directional'][link]={'before_all':stats([float(x['slant_difference_m']) for x in a.values()]),'clean_all':stats([float(x['slant_difference_m']) for x in b.values()]),'paired_before':stats([float(a[t]['slant_difference_m']) for t in same]),'paired_clean':stats([float(b[t]['slant_difference_m']) for t in same]),'added_gnss_epochs':len(b.keys()-a.keys()),'lost_gnss_epochs':len(a.keys()-b.keys()),'nearest_selected_range_changed_on_common_epochs':sum(a[t]['uwb_m']!=b[t]['uwb_m'] for t in same)}
    row['clean_valid_fraction_using_original_observed_denominator']=after['formation_reference201']['valid']/before['formation_reference201']['clusters'];result['batches'][batch]=row
old=json.loads((B/'rte_variant_summary.json').read_text())['cases'];new=json.loads((O/'rte_clean_summary.json').read_text())['cases']
for c in json.loads((O/'clean_replay_protocol.json').read_text())['cases']:
    a=old[c['baseline_name']];b=new[c['name']];oldrows=read(B/(c['baseline_name']+'_output.csv'))[:-1];newrows=read(O/c['output_file'])[:-1];tt=np.array([int(x['timestamp_ns']) for x in oldrows],np.int64);pairs=0;changed=0;max_xy=0.
    for x in newrows:
        t=int(x['timestamp_ns']);i=int(np.searchsorted(tt,t));j=min([k for k in [i-1,i] if 0<=k<len(tt)],key=lambda k:abs(int(tt[k])-t))
        if abs(int(tt[j])-t)>2_000_000:continue
        y=oldrows[j];pairs+=1;changed+=int(x['status']!=y['status'])
        if x['status']=='1' and y['status']=='1':max_xy=max(max_xy,max(abs(float(x[k])-float(y[k])) for k in ['x_1','y_1','x_2','y_2','x_3','y_3']))
    result['rte'][c['name']]={'before':a,'clean':b,'removed_input_range_rows':len(c['removed_ranges']),'aligned_snapshots_within2ms':pairs,'different_status_aligned_snapshots':changed,'max_ready_position_component_difference_m':max_xy}
(O/'before_after_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
