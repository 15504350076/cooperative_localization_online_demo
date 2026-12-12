#!/usr/bin/env python3
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

p=argparse.ArgumentParser();p.add_argument('output',type=Path);p.add_argument('prior',type=Path);args=p.parse_args()
out=args.output;prior=args.prior
run=json.loads((out/'run_results.json').read_text());assert len(run)==2 and all(x['exit']==0 for x in run)
protocol=json.loads((out/'replay_protocol.json').read_text())
names={0:'NO_ESTIMATE',1:'READY',2:'UNOBSERVABLE',3:'NOT_CONVERGED',4:'AMBIGUOUS',5:'NUMERICAL_FAILURE',6:'STALE',7:'RESIDUAL_REJECTED'}
result={'scope':'unchanged official RTE evaluator, full common raw IMU/range interval','cases':{},'run_results':run}
raw_rows=None
for case,file in [('recorded_raw','rte_recorded_raw_output.csv'),('ideal_stationary','rte_ideal_stationary_output.csv')]:
    with (out/file).open() as f:rows=list(csv.DictReader(f))
    probes=[x for x in rows if int(x['timestamp_ns'])>protocol['common_end_ns']]
    rows=[x for x in rows if int(x['timestamp_ns'])<=protocol['common_end_ns']]
    assert rows and np.all(np.diff([int(x['timestamp_ns']) for x in rows])>0)
    ready=[x for x in rows if int(x['status'])==1 and int(x['initialized'])==1 and int(x['state_timestamp_ns'])>0]
    statuses=collections.Counter(names[int(x['status'])] for x in rows)
    local=np.array([[[float(x[f'local_x_{j}']),float(x[f'local_y_{j}'])] for j in [1,2,3]] for x in rows])
    assert np.isfinite(local).all()
    times=np.array([int(x['timestamp_ns']) for x in rows],dtype=np.int64)
    spans=np.zeros((len(rows),3))
    for i,t in enumerate(times):
        first=int(np.searchsorted(times,t-5_000_000_000,side='left'))
        spans[i]=np.linalg.norm(np.ptp(local[first:i+1],axis=0),axis=1)
    passed=np.flatnonzero(spans.max(axis=1)>=10)
    first_ready=[float(x['elapsed_s']) for x in ready[:1]]
    result['cases'][case]={'physical_rows':len(rows),'excluded_post_input_probe_rows':len(probes),'status_counts':dict(statuses),
        'ready_rows':len(ready),'initialized_rows':sum(int(x['initialized']) for x in rows),
        'first_ready_elapsed_s':first_ready[0] if first_ready else None,
        'max_corrections':max(int(x['corrections']) for x in rows),'last_accepted_ranges':int(rows[-1]['accepted_ranges']),
        'last_rejected_ranges':int(rows[-1]['rejected_ranges']),'last_active_edges':int(rows[-1]['active_edges']),
        'last_sample_counts':[int(rows[-1][f'samples_{e}']) for e in ['12','13','23']],
        'last_local_xy_m':local[-1].tolist(),'max_local_xy_norm_m':np.linalg.norm(local,axis=2).max(axis=0).tolist(),
        'first_saved_5s_window_span_ge10m_elapsed_s':float(rows[int(passed[0])]['elapsed_s']) if len(passed) else None,
        'max_saved_5s_window_span_m':spans.max(axis=0).tolist(),
        'window_span_note':'approximate reconstruction from saved evaluator rows, not the exact 50Hz internal pose queue',
        'first_local_ready_elapsed_s':[next((float(x['elapsed_s']) for x in rows if x[f'local_ready_{j}']=='1'),None) for j in [1,2,3]],
        'any_local_fault':[any(x[f'fault_{j}']=='1' for x in rows) for j in [1,2,3]],
        'maximum_step_solve_ms':max(float(x['solve_ms']) for x in rows)}
    with (out/(case+'_window_spans.csv')).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['timestamp_ns','elapsed_s','status','span_201_m','span_202_m','span_203_m'])
        for x,span in zip(rows,spans):w.writerow([x['timestamp_ns'],x['elapsed_s'],names[int(x['status'])],*span])
    if case=='recorded_raw':raw_rows=ready

# Score only initialized READY estimates, using the actual aligned state time.
valid={int(x['state_timestamp_ns']):x for x in raw_rows}
times=np.array(sorted(valid),dtype=np.int64)
with (prior/'gnss_matched_triads.csv').open(encoding='utf-8-sig') as f:gnss=list(csv.DictReader(f))
matches=[]
for g in gnss:
    if not len(times):break
    t=int(g['stamp_ns']);i=int(np.searchsorted(times,t));choices=[j for j in [i-1,i] if 0<=j<len(times)]
    j=min(choices,key=lambda j:abs(int(times[j])-t))
    if abs(int(times[j])-t)>100_000_000:continue
    x=valid[int(times[j])];p=np.array([[float(x[f'x_{j}']),float(x[f'y_{j}'])] for j in [1,2,3]])
    row={'gnss_stamp_ns':t,'rte_state_stamp_ns':int(times[j]),'state_minus_gnss_ms':(int(times[j])-t)/1e6}
    for edge,(a,b) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
        row['rte_'+edge+'_m']=float(np.linalg.norm(p[a]-p[b]))
        row['gnss_slant_'+edge+'_m']=float(g['gnss_slant_'+edge+'_m'])
        row['difference_'+edge+'_m']=row['rte_'+edge+'_m']-row['gnss_slant_'+edge+'_m']
    matches.append(row)
result['gnss_comparison']={'gnss_input_to_filter':False,'max_pairing_delta_ms':100,'matched_ready_epochs':len(matches),
    'metrics':{e:{'mean_difference_m':float(np.mean([x['difference_'+e+'_m'] for x in matches])),
                  'rms_difference_m':float(np.sqrt(np.mean(np.square([x['difference_'+e+'_m'] for x in matches]))))} for e in ['12','13','23']} if matches else None,
    'interpretation':'held-out distance consistency only; absent if no valid RTE estimate'}
fields=list(matches[0]) if matches else ['gnss_stamp_ns','rte_state_stamp_ns','state_minus_gnss_ms','rte_12_m','gnss_slant_12_m','difference_12_m','rte_13_m','gnss_slant_13_m','difference_13_m','rte_23_m','gnss_slant_23_m','difference_23_m']
with (out/'rte_vs_gnss_ready_only.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(matches)
root=out.parents[2];before=json.loads((out/'source_hashes_before.json').read_text())
assert before=={f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in before}
result['source_unchanged_count']=len(before)
result['library_hashes']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [out/'build/libzju_coop_rte.so',out/'build/libzju_coop.so',out/'evaluate_rte']}
(out/'rte_replay_summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))
print(json.dumps(result,ensure_ascii=False))
