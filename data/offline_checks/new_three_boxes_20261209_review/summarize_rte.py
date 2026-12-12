import csv,json,pathlib
from collections import Counter
import numpy as np
O=pathlib.Path(__file__).parent
assert json.loads((O/'rte_complete.json').read_text())['ok']
P=json.loads((O/'rte_protocol.json').read_text())
status={0:'NO_ESTIMATE',1:'READY',2:'UNOBSERVABLE',3:'NOT_CONVERGED',4:'AMBIGUOUS',5:'NUMERICAL_FAILURE',6:'STALE',7:'RESIDUAL_REJECTED'}
result={'scope':P['scope'],'cases':{}}
for c in P['cases']:
    with (O/c['output_file']).open() as f:allrows=list(csv.DictReader(f))
    rows=[x for x in allrows if int(x['timestamp_ns'])<=c['end_ns']]
    ready=[x for x in rows if x['status']=='1' and x['initialized']=='1' and int(x['state_timestamp_ns'])>0]
    v={'duration_s':c['duration_s'],'rows':len(rows),'excluded_probe_rows':len(allrows)-len(rows),'status_counts':dict(Counter(status[int(x['status'])] for x in rows)),'ready_rows':len(ready),'max_corrections':max(int(x['corrections']) for x in rows),'max_accepted_ranges':max(int(x['accepted_ranges']) for x in rows),'max_rejected_ranges':max(int(x['rejected_ranges']) for x in rows),'max_active_edges':max(int(x['active_edges']) for x in rows),'locals':{},'gnss_matches':0,'gnss_metrics':None}
    for node in [1,2,3]:
        local=[x for x in rows if x[f'local_ready_{node}']=='1'];xy=np.array([[float(x[f'local_x_{node}']),float(x[f'local_y_{node}'])] for x in local])
        v['locals'][str(node+200)]={'first_ready_s':next((float(x['elapsed_s']) for x in local),None),'first_fault_s':next((float(x['elapsed_s']) for x in rows if x[f'fault_{node}']=='1'),None),'calibration_counts':dict(Counter(x[f'calibration_{node}'] for x in rows)),'final_calibration':int(rows[-1][f'calibration_{node}']),'final_local_xy_m':[float(rows[-1][f'local_x_{node}']),float(rows[-1][f'local_y_{node}'])],'max_displacement_from_first_local_m':float(np.linalg.norm(xy-xy[0],axis=1).max()) if len(xy) else None}
    if ready:
        with (O/c['batch']/'gnss_triads.csv').open(encoding='utf-8-sig') as f:tri=list(csv.DictReader(f))
        unique={int(x['state_timestamp_ns']):x for x in ready};times=np.array(sorted(unique),np.int64);matches=[]
        for z in tri:
            t=int(z['header_ns']);i=int(np.searchsorted(times,t));near=min([j for j in [i-1,i] if 0<=j<len(times)],key=lambda j:abs(int(times[j])-t))
            if abs(int(times[near])-t)>100_000_000:continue
            row=unique[int(times[near])];xy=np.array([[float(row[f'x_{node}']),float(row[f'y_{node}'])] for node in [1,2,3]])
            assert np.isfinite(xy).all()
            d={e:float(np.linalg.norm(xy[a]-xy[b]))-float(z[f'gnss_horizontal_{e}_m']) for e,(a,b) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items()};matches.append(d)
        v['gnss_matches']=len(matches)
        if matches:v['gnss_metrics']={e:{'n':len(matches),'rms_distance_difference_m':float(np.sqrt(np.mean([x[e]**2 for x in matches])))} for e in ['12','13','23']}
    result['cases'][c['name']]=v
(O/'rte_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps(result,ensure_ascii=False))
