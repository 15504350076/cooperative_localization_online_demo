import csv,json,pathlib
from collections import Counter
import numpy as np
O=pathlib.Path(__file__).parent;G=json.loads((O/'gate1_protocol.json').read_text());c=dict(G['baseline_case']);c.update(name='A_1051_transition_150s_gate1',output_file=G['output_file']);cases=[c]
if (O/'rte_extended_complete.json').exists():
    assert json.loads((O/'rte_extended_complete.json').read_text())['ok'];cases+=json.loads((O/'rte_extended_protocol.json').read_text())['cases']
status={0:'NO_ESTIMATE',1:'READY',2:'UNOBSERVABLE',3:'NOT_CONVERGED',4:'AMBIGUOUS',5:'NUMERICAL_FAILURE',6:'STALE',7:'RESIDUAL_REJECTED'}
def st(v):
    a=np.asarray(v,float)
    return {'n':len(a),'mean':float(a.mean()),'rms':float(np.sqrt(np.mean(a*a))),'abs_p95':float(np.quantile(abs(a),.95)),'max_abs':float(abs(a).max())} if len(a) else {'n':0}
result={'scope':'Parameter and bounded-duration diagnostics; READY coverage, internal range residual and GNSS pair-distance consistency have separate meanings.','cases':{}}
for c in cases:
    with (O/c['output_file']).open() as f:allrows=list(csv.DictReader(f))
    rows=[x for x in allrows if int(x['timestamp_ns'])<=c['end_ns']];ready=[x for x in rows if x['status']=='1' and x['initialized']=='1' and int(x['state_timestamp_ns'])>0]
    v={'duration_s':c['duration_s'],'rows':len(rows),'excluded_probe_rows':len(allrows)-len(rows),'status_counts':dict(Counter(status[int(x['status'])] for x in rows)),'ready_rows':len(ready),'ready_fraction':len(ready)/len(rows),'first_ready_s':float(ready[0]['elapsed_s']) if ready else None,'last_ready_s':float(ready[-1]['elapsed_s']) if ready else None,'max_corrections':max(int(x['corrections']) for x in rows),'internal_range_rms_ready':st([float(x['rms_m']) for x in ready]),'gnss_matches':0,'gnss_metrics':None,'locals':{},'ready_intervals_s':[]}
    begin=None;last=None
    for x in rows:
        if x['status']=='1' and begin is None:begin=float(x['elapsed_s'])
        if x['status']!='1' and begin is not None:v['ready_intervals_s'].append([begin,last]);begin=None
        last=float(x['elapsed_s'])
    if begin is not None:v['ready_intervals_s'].append([begin,last])
    for node in [1,2,3]:v['locals'][str(node+200)]={'first_ready_s':next((float(x['elapsed_s']) for x in rows if x[f'local_ready_{node}']=='1'),None),'first_fault_s':next((float(x['elapsed_s']) for x in rows if x[f'fault_{node}']=='1'),None),'final_local_xy_m':[float(rows[-1][f'local_x_{node}']),float(rows[-1][f'local_y_{node}'])]}
    matches=[]
    if ready:
        with (O/c['batch']/'gnss_triads.csv').open(encoding='utf-8-sig') as f:tri=list(csv.DictReader(f))
        unique={int(x['state_timestamp_ns']):x for x in ready};times=np.array(sorted(unique),np.int64)
        for z in tri:
            t=int(z['header_ns'])
            if not c['start_ns']<=t<=c['end_ns']:continue
            i=int(np.searchsorted(times,t));near=min([j for j in [i-1,i] if 0<=j<len(times)],key=lambda j:abs(int(times[j])-t))
            if abs(int(times[near])-t)>100_000_000:continue
            row=unique[int(times[near])];xy=np.array([[float(row[f'x_{node}']),float(row[f'y_{node}'])] for node in [1,2,3]]);assert np.isfinite(xy).all()
            m={'gnss_ns':t,'rte_state_ns':int(times[near]),'elapsed_s':(t-c['start_ns'])/1e9,'time_difference_ms':(int(times[near])-t)/1e6}
            for edge,(a,b) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
                d=float(np.linalg.norm(xy[a]-xy[b]));m['rte_'+edge+'_m']=d;m['gnss_horizontal_'+edge+'_m']=float(z[f'gnss_horizontal_{edge}_m']);m['gnss_slant_'+edge+'_m']=float(z[f'gnss_slant_{edge}_m']);m['horizontal_difference_'+edge+'_m']=d-m['gnss_horizontal_'+edge+'_m'];m['slant_difference_'+edge+'_m']=d-m['gnss_slant_'+edge+'_m']
            matches.append(m)
    v['gnss_matches']=len(matches)
    if matches:
        v['gnss_metrics']={edge:{'horizontal_difference':st([x[f'horizontal_difference_{edge}_m'] for x in matches]),'slant_difference':st([x[f'slant_difference_{edge}_m'] for x in matches])} for edge in ['12','13','23']}
        with (O/(c['name']+'_gnss_comparison.csv')).open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=list(matches[0]));w.writeheader();w.writerows(matches)
    result['cases'][c['name']]=v
(O/'rte_variant_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False));print(json.dumps(result,ensure_ascii=False))
