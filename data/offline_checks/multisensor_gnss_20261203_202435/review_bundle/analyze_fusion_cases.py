#!/usr/bin/env python3
import csv
import json
import collections
from pathlib import Path
import sys
import numpy as np

out=Path(sys.argv[1])
def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def stats(x):
    a=np.asarray(x,float)
    return {'n':len(a),'mean':float(a.mean()),'std_population':float(a.std()),'median':float(np.median(a)),
        'rms':float(np.sqrt(np.mean(a*a))),'p05':float(np.quantile(a,.05)),'p95':float(np.quantile(a,.95)),
        'min':float(a.min()),'max':float(a.max())} if len(a) else {'n':0}
def nearest(times,t):
    i=int(np.searchsorted(times,t));return min([j for j in [i-1,i] if 0<=j<len(times)],key=lambda j:abs(int(times[j])-t))
result={'scope':'conditional replay of the unchanged joint 15N SDK; GNSS excluded from filter and initialization','cases':{}}
cases={}
seed=json.loads((out/'fusion_input_protocol.json').read_text())['uwb_seed']['position_m']
seed=np.asarray(seed)
for case in ['nominal','rotated']:
    folder=out/f'fusion_aligned200_{case}_full'
    summary=json.loads((folder/'summary.json').read_text());assert summary['ok']
    rows=read(folder/'state_records.csv');assert len(rows)==summary['frames']*3
    times=np.array([int(r['stamp_ns']) for r in rows[::3]],np.int64)
    for start in range(0,len(rows),3):assert [int(r['node_id']) for r in rows[start:start+3]]==[1,2,3]
    t=np.array([float(r['time_s']) for r in rows[::3]])
    fused=np.array([[float(r[k]) for k in ['fused_abs_x_m','fused_abs_y_m','fused_abs_z_m']] for r in rows]).reshape(-1,3,3)
    ins=np.array([[float(r[k]) for k in ['ins_x_m','ins_y_m','ins_z_m']] for r in rows]).reshape(-1,3,3)
    valid=np.array([int(r['position_valid']) for r in rows]).reshape(-1,3).all(axis=1)
    assert np.isfinite(fused).all() and np.isfinite(ins).all() and np.all(np.diff(times)>0)
    diag=read(folder/'range_diagnostics.csv')
    accepted=[r for r in diag if int(r['filter_updated']) and int(r['update'])==0]
    assert len(accepted)==summary['accepted_ranges']
    last=int(accepted[-1]['stamp_ns']) if accepted else 0
    cal=json.loads((out/'fusion_input_protocol.json').read_text())['calibration_end_ns']
    r={'summary':summary,'last_accepted_range_time_after_init_s':(last-cal)/1e9,
       'seconds_from_last_accepted_range_to_end':summary['simulation_s']-(last-cal)/1e9,
       'processing_counts':dict(collections.Counter(int(x['processing']) for x in diag)),
       'range_update_counts':dict(collections.Counter(int(x['update']) for x in diag)),
       'accepted_range_fraction':len(accepted)/len(diag),'relative_state_change':{},'edge_statistics':{},'accepted_by_edge':{}}
    for edge,(j,k) in {'12':(1,2),'13':(1,3),'23':(2,3)}.items():
        a=[x for x in accepted if tuple(sorted((int(x['src']),int(x['dst']))))==(j,k)]
        r['accepted_by_edge'][edge]={'count':len(a),'last_time_after_init_s':(int(a[-1]['stamp_ns'])-cal)/1e9 if a else None}
    for node in [1,2]:
        rel=fused[:,node]-fused[:,0]
        irel=ins[:,node]-ins[:,0]
        r['relative_state_change'][str(node+1)]={
            'fused_end_xyz_m':rel[-1].tolist(),'ins_end_xyz_m':irel[-1].tolist(),
            'fused_change_from_initial_uwb_seed_m':float(np.linalg.norm(rel[-1]-(seed[node]-seed[0]))),
            'ins_change_from_initial_uwb_seed_m':float(np.linalg.norm(irel[-1]-(seed[node]-seed[0]))),
            'fused_relative_up_m':stats(rel[:,2]),'ins_relative_up_m':stats(irel[:,2])}
    compact=[]
    for i in range(len(times)):
        x={'stamp_ns':int(times[i]),'time_s':float(t[i]),'sdk_all_position_valid':int(valid[i])}
        for edge,(j,k) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():
            x['fused_slant_'+edge+'_m']=float(np.linalg.norm(fused[i,j]-fused[i,k]))
            x['fused_horizontal_'+edge+'_m']=float(np.linalg.norm(fused[i,j,:2]-fused[i,k,:2]))
            x['ins_slant_'+edge+'_m']=float(np.linalg.norm(ins[i,j]-ins[i,k]))
        compact.append(x)
    with (out/f'fusion_{case}_distances.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(compact[0]));w.writeheader();w.writerows(compact)
    for edge in ['12','13','23']:
        r['edge_statistics'][edge]={key:stats([x[key+'_'+edge+'_m'] for x in compact]) for key in ['fused_slant','fused_horizontal','ins_slant']}
        distance=np.asarray([x['fused_slant_'+edge+'_m'] for x in compact])
        for threshold in [10,100,1000]:
            exceeded=np.flatnonzero(distance>threshold)
            r['edge_statistics'][edge]['first_above_'+str(threshold)+'m_after_init_s']=float(t[exceeded[0]]) if len(exceeded) else None
    result['cases'][case]=r
    cases[case]={'times':times,'distances':compact}

common=[]
gnss=read(out/'uwb_vs_gnss_matched.csv')
for row in gnss:
    t=int(row['stamp_ns']);x={k:float(v) if k not in ['stamp_ns','uwb_stamp_ns'] else int(v) for k,v in row.items()}
    for case,cache in cases.items():
        if t<int(cache['times'][0]) or t>int(cache['times'][-1]):break
        i=nearest(cache['times'],t)
        if abs(int(cache['times'][i])-t)>100_000_000:break
        d=cache['distances'][i]
        for edge in ['12','13','23']:
            x[f'{case}_fusion_slant_{edge}_m']=d['fused_slant_'+edge+'_m']
            x[f'{case}_fusion_horizontal_{edge}_m']=d['fused_horizontal_'+edge+'_m']
            x[f'{case}_ins_slant_{edge}_m']=d['ins_slant_'+edge+'_m']
    else:common.append(x)
with (out/'all_methods_gnss_common_epochs.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(common[0]));w.writeheader();w.writerows(common)
result['common_gnss_epoch_count']=len(common)
result['gnss_difference_metrics']={}
for method in ['uwb','nominal_fusion_slant','rotated_fusion_slant','nominal_ins_slant']:
    result['gnss_difference_metrics'][method]={edge:stats([x[f'{method}_{edge}_m']-x[f'gnss_slant_{edge}_m'] for x in common]) for edge in ['12','13','23']}
result['metric_interpretation']='signed distances and RMS differences to held-out GNSS outputs; not errors against surveyed position truth'
(out/'multisensor_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps(result,ensure_ascii=False,indent=2))
