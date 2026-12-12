import csv,json,pathlib
import numpy as np
O=pathlib.Path(__file__).parent;C=json.loads((O/'config.json').read_text());R=pathlib.Path(C['root'])
result={'source_rules':[],'cases':{},'snapshot_reconstruction_note':'5s spans and predicted pair distances are reconstructed from20Hz evaluator snapshots; they are diagnostics, not additional localization outputs or exact per-packet rejection reasons.'}
lines=(R/'src/rte/three_vehicle_rte.cpp').read_text().splitlines()
for a,b in [(184,204),(271,276),(330,352),(453,460)]:result['source_rules'].append({'file':'src/rte/three_vehicle_rte.cpp','first_line':a,'last_line':b,'text':'\n'.join(lines[a-1:b])})
for case in json.loads((O/'rte_extended_protocol.json').read_text())['cases']:
    with (O/case['output_file']).open() as f:rows=[x for x in csv.DictReader(f) if int(x['timestamp_ns'])<=case['end_ns']]
    tt=np.array([int(x['timestamp_ns']) for x in rows],np.int64);v={'all_local_nodes_ever_ready':all(any(x[f'local_ready_{n}']=='1' for x in rows) for n in [1,2,3]),'any_local_fault':any(x[f'fault_{n}']=='1' for x in rows for n in [1,2,3]),'snapshots':[],'max_first150s_5s_bbox_span_m':0.}
    for node in [1,2,3]:
        xy=np.array([[float(x[f'local_x_{node}']),float(x[f'local_y_{node}'])] for x in rows]);best=0.
        for i,t in enumerate(tt):
            if t>case['start_ns']+150_000_000_000:break
            j=int(np.searchsorted(tt,t-5_000_000_000));p=xy[j:i+1];best=max(best,float(np.linalg.norm(np.ptp(p,axis=0))))
        v['max_first150s_5s_bbox_span_m']=max(v['max_first150s_5s_bbox_span_m'],best)
    with (O/case['batch']/'uwb_shared_201.csv').open(encoding='utf-8-sig') as f:rr=list(csv.DictReader(f))
    for t in [90,120,150,200,300,500,599]:
        x=min(rows,key=lambda x:abs(float(x['elapsed_s'])-t));time=int(x['timestamp_ns']);xy=np.array([[float(x[f'x_{n}']),float(x[f'y_{n}'])] for n in [1,2,3]])
        z={k:x[k] for k in ['elapsed_s','status','state_timestamp_ns','corrections','active_edges','accepted_ranges','rejected_ranges']};z['prediction_minus_measured_m']={}
        for edge,(a,b) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
            p=[r for r in rr if r['src']+r['dst']==edge and abs(int(r['header_ns'])-time)<=100_000_000 and np.isfinite(float(r['distance_m'])) and float(r['distance_m'])>0]
            if p:
                r=min(p,key=lambda r:abs(int(r['header_ns'])-time));z['prediction_minus_measured_m'][edge]=float(np.linalg.norm(xy[a]-xy[b]))-float(r['distance_m'])
        v['snapshots'].append(z)
    result['cases'][case['name']]=v
(O/'rte_diagnosis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
