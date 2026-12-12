#!/usr/bin/env python3
"""Whole-record geometry/held-out GNSS checks, plus deterministic RTE segment selection."""
import csv
import ctypes as C
import hashlib
import json
import sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np

O=Path(sys.argv[1]);R=Path(json.loads((O.parent/'config.json').read_text())['root'])
Q=json.loads((O/'quality_summary.json').read_text());assert 'wall_s' in Q
def read(name):
    with (O/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def write(name,fields,rows):
    with (O/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def stats(x):
    a=np.asarray(x,float);a=a[np.isfinite(a)]
    return {'n':len(a),'mean':float(a.mean()),'std':float(a.std()),'median':float(np.median(a)),'rms':float(np.sqrt(np.mean(a*a))),'p05':float(np.quantile(a,.05)),'p95':float(np.quantile(a,.95)),'min':float(a.min()),'max':float(a.max()),'abs_p95':float(np.quantile(abs(a),.95))} if len(a) else {'n':0}
def nearest(ts,t):
    i=int(np.searchsorted(ts,t));return min([j for j in [i-1,i] if 0<=j<len(ts)],key=lambda j:abs(int(ts[j])-int(t)))
def ecef(llh):
    lat,lon=np.deg2rad(llh[:,:2]).T;h=llh[:,2];a=6378137.;f=1/298.257223563;e2=f*(2-f);n=a/np.sqrt(1-e2*np.sin(lat)**2)
    return np.column_stack(((n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)))
g={};uwb={};starts=[];ends=[]
for b in [201,202,203]:
    rows=read(f'gnss_{b}.csv');rows=[x for x in rows if int(x['status'])>=0 and np.isfinite([float(x[k]) for k in ['lat','lon','alt']]).all()]
    t=np.array([int(x['header_ns']) for x in rows],np.int64);assert np.all(np.diff(t)>0)
    llh=np.array([[float(x[k]) for k in ['lat','lon','alt']] for x in rows]);g[b]={'t':t,'llh':llh,'ecef':ecef(llh),'rows':rows}
    starts.extend([int(t[0]),Q['boxes'][str(b)]['streams']['imu']['first_ns']]);ends.extend([int(t[-1]),Q['boxes'][str(b)]['streams']['imu']['last_ns']])
    rows=read(f'uwb_own_{b}.csv')
    for target in sorted(set(int(x['dst']) for x in rows)):
        a=[x for x in rows if int(x['dst'])==target];ts=np.array([int(x['header_ns']) for x in a],np.int64);assert np.all(np.diff(ts)>=0)
        uwb[(b-200,target)]={'t':ts,'rows':a}
start=max(starts);end=min(ends);origin=g[201]['llh'][0];lat,lon=np.deg2rad(origin[:2]);rot=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
for b,v in g.items():
    v['enu']=(v['ecef']-g[201]['ecef'][0])@rot.T
    rows=[]
    for i,t in enumerate(v['t']):rows.append({'header_ns':int(t),'time_s':(int(t)-start)/1e9,'east_m':v['enu'][i,0],'north_m':v['enu'][i,1],'up_m':v['enu'][i,2]})
    write(f'gnss_{b}_enu.csv',list(rows[0]),rows)

# Only numeric clock matching is established; temporal tolerances are explicit.
triads={}
for cap_ms in [50,200,500]:
    tr=[]
    for i,t in enumerate(g[201]['t']):
        if not start<=t<=end:continue
        ids={201:i,202:nearest(g[202]['t'],t),203:nearest(g[203]['t'],t)}
        tt=[int(g[b]['t'][j]) for b,j in ids.items()]
        if max(tt)-min(tt)>cap_ms*1e6:continue
        x={'header_ns':int(t),'time_s':(int(t)-start)/1e9,'gnss_span_ms':(max(tt)-min(tt))/1e6}
        for edge,(a,b) in {'12':(201,202),'13':(201,203),'23':(202,203)}.items():
            delta=g[b]['enu'][ids[b]]-g[a]['enu'][ids[a]]
            x['gnss_horizontal_'+edge+'_m']=float(np.linalg.norm(delta[:2]));x['gnss_slant_'+edge+'_m']=float(np.linalg.norm(delta))
        tr.append(x)
    triads[cap_ms]=tr
tr=triads[200];assert tr,'No three-GNSS epochs under primary time cap'
write('gnss_triads.csv',list(tr[0]),tr)
consistency=[]
for x in tr:
    for (src,dst),v in uwb.items():
        j=nearest(v['t'],x['header_ns']);row=v['rows'][j];dt=int(row['header_ns'])-x['header_ns'];d=float(row['distance_m'])
        if abs(dt)>100_000_000 or not np.isfinite(d) or d<=0:continue
        edge=''.join(map(str,sorted((src,dst))))
        consistency.append({'header_ns':x['header_ns'],'time_s':x['time_s'],'src':src,'dst':dst,'uwb_minus_gnss_time_ms':dt/1e6,'gnss_span_ms':x['gnss_span_ms'],'uwb_m':d,'gnss_slant_m':x['gnss_slant_'+edge+'_m'],'gnss_horizontal_m':x['gnss_horizontal_'+edge+'_m'],'slant_difference_m':d-x['gnss_slant_'+edge+'_m']})
write('uwb_gnss_consistency.csv',list(consistency[0]),consistency)

# Same-rolling clustering does not join a reused counter across distant times.
selected={(1,2):0,(1,3):1,(2,3):2};groups=defaultdict(list)
for key,k in selected.items():
    for x in uwb[key]['rows']:groups[int(x['rolling'])].append((int(x['header_ns']),k,float(x['distance_m'])))
clusters=[]
for rolling,rows in groups.items():
    rows.sort();block=[]
    for x in rows:
        if block and x[0]-block[-1][0]>100_000_000:clusters.append((rolling,block));block=[]
        block.append(x)
    if block:clusters.append((rolling,block))
clusters.sort(key=lambda z:z[1][0][0])
class Ranges(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('ids',C.c_uint32*3),('reserved',C.c_uint32),('d12',C.c_double),('d13',C.c_double),('d23',C.c_double),('height',C.c_double)]
class Formation(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('disposition',C.c_int32),('reserved0',C.c_uint32),('ids',C.c_uint32*3),('reserved1',C.c_uint32),('x',C.c_double*3),('y',C.c_double*3),('area',C.c_double)]
libpath=Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/new_three_boxes_20261209_review/build/libzju_coop.so');lib=C.CDLL(str(libpath))
for name,typ in [('zju_coop_three_node_ranges_init',Ranges),('zju_coop_three_node_formation_init',Formation)]:
    getattr(lib,name).argtypes=[C.POINTER(typ)];getattr(lib,name).restype=C.c_int32
lib.zju_coop_solve_three_node_formation.argtypes=[C.POINTER(Ranges),C.POINTER(Formation)];lib.zju_coop_solve_three_node_formation.restype=C.c_int32
header=(R/'include/zju_coop/c_api.h').read_text()
import re
solved=int(re.search(r'#define ZJU_COOP_FORMATION_SOLVED\s+\(\(zju_coop_formation_disposition_t\)(\d+)\)',header).group(1))
def solve(d):
    a=Ranges();f=Formation();assert lib.zju_coop_three_node_ranges_init(C.byref(a))==0 and a.size==C.sizeof(a)
    assert lib.zju_coop_three_node_formation_init(C.byref(f))==0 and f.size==C.sizeof(f)
    a.ids[:]=[1,2,3];a.d12,a.d13,a.d23=d;a.height=.001
    assert lib.zju_coop_solve_three_node_formation(C.byref(a),C.byref(f))==0
    return f
test=solve([3.,4.,5.]);assert test.disposition==solved and abs(test.x[2])<1e-10 and abs(test.y[2]-4)<1e-10
geom=[]
for rolling,rows in clusters:
    chosen={}
    for t,k,d in rows:chosen.setdefault(k,(t,d))
    x={'header_ns':rows[0][0],'time_s':(rows[0][0]-start)/1e9,'rolling':rolling,'edges_seen':len(chosen),'span_ms':(max(t for t,d in chosen.values())-min(t for t,d in chosen.values()))/1e6,'valid':0,'disposition':'INCOMPLETE','d12_m':None,'d13_m':None,'d23_m':None,'x202_m':None,'y202_m':None,'x203_m':None,'y203_m':None}
    for k,key in enumerate(['d12_m','d13_m','d23_m']):
        if k in chosen:x[key]=chosen[k][1]
    if len(chosen)==3:
        if x['span_ms']>10:x['disposition']='SPAN_OVER_10MS'
        else:
            f=solve([chosen[k][1] for k in range(3)]);x['disposition']=str(f.disposition);x['valid']=int(f.disposition==solved)
            if x['valid']:x.update(x202_m=f.x[1],y202_m=f.y[1],x203_m=f.x[2],y203_m=f.y[2])
    geom.append(x)
write('formation_epochs.csv',list(geom[0]),geom)
geom_all=geom
geom=[x for x in geom_all if start<=x['header_ns']<=end]

# Reciprocal differences preserve direction and are matched by rolling and <=50ms.
reciprocal=[]
for src,dst in [(1,2),(1,3),(2,3)]:
    if (src,dst) not in uwb or (dst,src) not in uwb:continue
    reverse=defaultdict(list)
    for x in uwb[(dst,src)]['rows']:reverse[int(x['rolling'])].append(x)
    for x in uwb[(src,dst)]['rows']:
        candidates=reverse[int(x['rolling'])]
        if not candidates:continue
        y=min(candidates,key=lambda y:abs(int(y['header_ns'])-int(x['header_ns'])))
        if abs(int(y['header_ns'])-int(x['header_ns']))>50_000_000:continue
        a,b=float(x['distance_m']),float(y['distance_m'])
        if a<=0 or b<=0:continue
        reciprocal.append({'header_ns':int(x['header_ns']),'time_s':(int(x['header_ns'])-start)/1e9,'edge':f'{src}{dst}','rolling':int(x['rolling']),'forward_m':a,'reverse_m':b,'forward_minus_reverse_m':a-b})
write('reciprocal_differences.csv',['header_ns','time_s','edge','rolling','forward_m','reverse_m','forward_minus_reverse_m'],reciprocal)

# Select by continuity before observing any RTE output; do not bridge IMU gaps.
intervals=[(start,end)]
for b in [201,202,203]:
    parts=[(int(x['start_ns']),int(x['end_ns'])) for x in read(f'imu_{b}_segments.csv')]
    intervals=[(max(a,c),min(b,d)) for a,b in intervals for c,d in parts if min(b,d)>max(a,c)]
intervals.sort(key=lambda x:(-(x[1]-x[0]),x[0]))
selection={'criterion':'longest all-three continuous IMU interval (no >100ms gap or rollback), earliest tie; first at most 300s; selection independent of RTE output','common_intervals_count':len(intervals),'intervals':[[a,b,(b-a)/1e9] for a,b in intervals],'selected':None}
if intervals and intervals[0][1]-intervals[0][0]>=60_000_000_000:
    a,b=intervals[0];selection['selected']={'start_ns':a,'end_ns':min(b,a+300_000_000_000),'duration_s':min((b-a)/1e9,300)}
(O/'rte_selection.json').write_text(json.dumps(selection,indent=2))
summary={'common_start_ns':start,'common_end_ns':end,'common_span_s':(end-start)/1e9,'gnss_origin_lla':origin.tolist(),'gnss_matching_counts':{str(k):len(v) for k,v in triads.items()},'gnss_spans_ms':stats([x['gnss_span_ms'] for x in tr]),'gnss_tracks':{},'directional_consistency':{},'reciprocal':{},'formation':{'recorded_clusters':len(geom_all),'clusters':len(geom),'complete':sum(x['edges_seen']==3 for x in geom),'complete_within_10ms':sum(x['edges_seen']==3 and x['span_ms']<=10 for x in geom),'complete_within_50ms':sum(x['edges_seen']==3 and x['span_ms']<=50 for x in geom),'valid':sum(x['valid'] for x in geom),'dispositions':dict(Counter(x['disposition'] for x in geom)),'library_sha256':hashlib.sha256(libpath.read_bytes()).hexdigest(),'scope':'common interval, same SDK geometry function as UWB-only node; pooled own one-way ranges, same rolling, max10ms; offline diagnostic, not DDS/online replay'},'longest_common_imu_interval':selection['selected']}
for b,v in g.items():
    mask=(v['t']>=start)&(v['t']<=end);xy=v['enu'][mask,:2]
    summary['gnss_tracks'][b]={'count':int(mask.sum()),'east_extent_m':float(np.ptp(xy[:,0])),'north_extent_m':float(np.ptp(xy[:,1])),'max_distance_from_own_first_m':float(np.linalg.norm(xy-xy[0],axis=1).max()),'start_end_distance_m':float(np.linalg.norm(xy[-1]-xy[0]))}
for src,dst in uwb:
    a=[x for x in consistency if x['src']==src and x['dst']==dst];summary['directional_consistency'][f'{src}{dst}']={'matched':len(a),'gnss_eligible':len(tr),'coverage':len(a)/len(tr),'difference':stats([x['slant_difference_m'] for x in a]),'time_delta_ms':stats([x['uwb_minus_gnss_time_ms'] for x in a])}
for edge in ['12','13','23']:summary['reciprocal'][edge]=stats([x['forward_minus_reverse_m'] for x in reciprocal if x['edge']==edge])
(O/'evaluation_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps(summary,ensure_ascii=False))
