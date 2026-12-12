#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path
from collections import Counter
import numpy as np

O=Path(sys.argv[1]);S=json.loads((O/'evaluation_summary.json').read_text());start=S['common_start_ns'];end=S['common_end_ns']
def read(f):
    with (O/f).open(encoding='utf-8-sig') as h:return list(csv.DictReader(h))
def nearest(t,x):
    i=int(np.searchsorted(t,x));return min([j for j in [i-1,i] if 0<=j<len(t)],key=lambda j:abs(int(t[j])-x))
def stats(x):
    a=np.asarray(x,float)
    return {'n':len(a),'mean':float(a.mean()),'rms':float(np.sqrt(np.mean(a*a))),'abs_p95':float(np.quantile(abs(a),.95)),'max_abs':float(abs(a).max())} if len(a) else {'n':0}
tri=read('gnss_triads.csv');t=np.array([int(x['header_ns']) for x in tri],np.int64);xy=[]
for b in [201,202,203]:
    rows=read(f'gnss_{b}_enu.csv');tt=np.array([int(x['header_ns']) for x in rows],np.int64);p=np.array([[float(x['east_m']),float(x['north_m'])] for x in rows]);xy.append(np.array([p[nearest(tt,int(x))] for x in t]))
xy=np.stack(xy,axis=1);active=[]
for i,stamp in enumerate(t):
    j=nearest(t,int(stamp)-5_000_000_000)
    if abs(int(stamp)-int(t[j])-5_000_000_000)<300_000_000 and np.linalg.norm(xy[i]-xy[j],axis=1).max()>=3:active.append((j,i))
assert active
motion_start=int(t[active[0][0]]);motion_end=int(t[active[-1][1]])
phases=[('initial_quiet',start,motion_start),('motion_envelope',motion_start,motion_end),('final_quiet',motion_end,end+1)]
geom=read('formation_reference201_epochs.csv');diff=read('uwb_gnss_consistency.csv');phase_rows=[]
for name,a,b in phases:
    gg=[x for x in geom if a<=int(x['header_ns'])<b];eligible=sum(a<=int(x)<b for x in t)
    v={'name':name,'start_ns':a,'end_ns':b,'duration_s':(b-a)/1e9,'observed_clusters':len(gg),'valid':sum(int(x['valid']) for x in gg),'valid_fraction_of_observed':sum(int(x['valid']) for x in gg)/len(gg) if gg else None,'gnss_epochs':eligible,'directional':{}}
    for link in ['12','13','23','21','31','32']:
        d=[x for x in diff if a<=int(x['header_ns'])<b and str(x['src'])+str(x['dst'])==link];v['directional'][link]={'coverage':len(d)/eligible if eligible else None,'difference':stats([float(x['slant_difference_m']) for x in d])}
    phase_rows.append(v)
q=json.loads((O/'quality_summary.json').read_text());gap=read('imu_203_gaps.csv')
shape=[]
for x in geom:
    if x['valid']!='1' or not start<=int(x['header_ns'])<=end:continue
    ds=[float(x[k]) for k in ['d12_m','d13_m','d23_m']]
    quality=2*np.sqrt(3)*ds[0]*float(x['y203_m'])/sum(d*d for d in ds)
    assert 0<=quality<=1+1e-8
    shape.append({'header_ns':int(x['header_ns']),'quality':float(quality)})
for phase in phase_rows:
    ss=[x['quality'] for x in shape if phase['start_ns']<=x['header_ns']<phase['end_ns']]
    phase['triangle_shape']={'valid_count':len(ss),'quality_median':float(np.median(ss)) if ss else None,'fraction_below_0_05':float(np.mean(np.array(ss)<.05)) if ss else None}
profile={'definition':'data-derived envelope: at least one GNSS horizontal displacement >=3m over5s; envelope spans first-to-last detected motion, including internal stops; not a ground-truth motion label','phases':phase_rows,'triangle_shape_definition':'Q=2sqrt(3)*base*height/sum(side^2); Q=1 equilateral, Q=0 collinear;0.05 is a descriptive flag only','imu203_missing_gap_duration_sum_s':sum(max(0,float(x['header_gap_ms'])/1000-.001) for x in gap if float(x['header_gap_ms'])>100)}
(O/'phase_summary.json').write_text(json.dumps(profile,indent=2,ensure_ascii=False,allow_nan=False))

protocol=json.loads((O/'rte_cases_protocol.json').read_text());runs=json.loads((O/'rte_run_results.json').read_text())
assert len(runs)==len(protocol['cases']) and all(x['exit']==0 for x in runs)
status={0:'NO_ESTIMATE',1:'READY',2:'UNOBSERVABLE',3:'NOT_CONVERGED',4:'AMBIGUOUS',5:'NUMERICAL_FAILURE',6:'STALE',7:'RESIDUAL_REJECTED'}
rte={'scope':protocol['scope'],'cases':{},'runs':runs}
for case in protocol['cases']:
    allrows=read(case['output_file']);rows=[x for x in allrows if int(x['timestamp_ns'])<=case['end_ns']]
    ready=[x for x in rows if x['status']=='1' and x['initialized']=='1' and int(x['state_timestamp_ns'])>0]
    v={'duration_s':case['duration_s'],'rows':len(rows),'excluded_probe_rows':len(allrows)-len(rows),'status_counts':dict(Counter(status[int(x['status'])] for x in rows)),'ready':len(ready),'max_corrections':max(int(x['corrections']) for x in rows),'locals':{},'gnss_matches':0,'gnss_metrics':None}
    for b in [1,2,3]:
        v['locals'][str(b+200)]={'ever_ready':any(x[f'local_ready_{b}']=='1' for x in rows),'first_ready_s':next((float(x['elapsed_s']) for x in rows if x[f'local_ready_{b}']=='1'),None),'first_fault_s':next((float(x['elapsed_s']) for x in rows if x[f'fault_{b}']=='1'),None),'final_calibration':int(rows[-1][f'calibration_{b}']),'final_local_xy_m':[float(rows[-1][f'local_x_{b}']),float(rows[-1][f'local_y_{b}'])]}
    unique={int(x['state_timestamp_ns']):x for x in ready};times=np.array(sorted(unique),np.int64);matches=[]
    for x in tri:
        if not len(times):break
        tt=int(x['header_ns']);i=nearest(times,tt)
        if abs(int(times[i])-tt)>100_000_000:continue
        r=unique[int(times[i])];p=np.array([[float(r[f'x_{b}']),float(r[f'y_{b}'])] for b in [1,2,3]]);z={'gnss_ns':tt,'rte_state_ns':int(times[i])}
        for edge,(a,b) in {'12':(0,1),'13':(0,2),'23':(1,2)}.items():z[edge]=float(np.linalg.norm(p[a]-p[b]))-float(x[f'gnss_slant_{edge}_m'])
        matches.append(z)
    v['gnss_matches']=len(matches)
    if matches:v['gnss_metrics']={e:stats([x[e] for x in matches]) for e in ['12','13','23']}
    rte['cases'][case['name']]=v
(O/'rte_summary.json').write_text(json.dumps(rte,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps({'phases':phase_rows,'gap_sum_s':profile['imu203_missing_gap_duration_sum_s'],'rte':rte},ensure_ascii=False))
