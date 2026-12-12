import csv,ctypes as C,json,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np

O=Path(sys.argv[1]);S=json.loads((O/'evaluation_summary.json').read_text());R=Path(json.loads((O.parent/'config.json').read_text())['root'])
start,end=S['common_start_ns'],S['common_end_ns']
def read(name):
    with (O/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def write(name,fields,rows):
    with (O/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def stats(x):
    a=np.asarray(x,float);a=a[np.isfinite(a)]
    return {'n':len(a),'mean':float(a.mean()),'rms':float(np.sqrt(np.mean(a*a))),'median':float(np.median(a)),'abs_p95':float(np.quantile(abs(a),.95)),'max_abs':float(abs(a).max())} if len(a) else {'n':0}
class Ranges(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('ids',C.c_uint32*3),('reserved',C.c_uint32),('d12',C.c_double),('d13',C.c_double),('d23',C.c_double),('height',C.c_double)]
class Form(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('status',C.c_int32),('reserved0',C.c_uint32),('ids',C.c_uint32*3),('reserved1',C.c_uint32),('x',C.c_double*3),('y',C.c_double*3),('area',C.c_double)]
lib=C.CDLL(str(Path('/home/pdq/Code/cooperative_localization_online_demo/cooperative_localization_online_demo/data/offline_checks/new_three_boxes_20261209_review/build/libzju_coop.so')))
lib.zju_coop_three_node_ranges_init.argtypes=[C.POINTER(Ranges)];lib.zju_coop_three_node_formation_init.argtypes=[C.POINTER(Form)];lib.zju_coop_solve_three_node_formation.argtypes=[C.POINTER(Ranges),C.POINTER(Form)]
edge={(1,2):0,(1,3):1,(2,3):2}
policies={'pooled':[x for b in [201,202,203] for x in read(f'uwb_own_{b}.csv')],'reference201':read('uwb_shared_201.csv')}
for policy,source in policies.items():
    groups=defaultdict(list);seen=set();duplicates=0;invalid=0
    for row in source:
        key=(int(row['src']),int(row['dst']),int(row['rolling']),int(row['header_ns']))
        if key in seen:duplicates+=1;continue
        seen.add(key);pair=tuple(sorted(key[:2]));d=float(row['distance_m'])
        if pair not in edge:continue
        invalid+=int(not np.isfinite(d) or d<=0)
        groups[key[2]].append((key[3],edge[pair],d,key[0],key[1]))
    clusters=[]
    for rolling,rows in groups.items():
        rows.sort();block=[]
        for r in rows:
            if block and r[0]-block[-1][0]>100_000_000:clusters.append((rolling,block));block=[]
            block.append(r)
        if block:clusters.append((rolling,block))
    clusters.sort(key=lambda z:z[1][0][0]);records=[]
    for rolling,rows in clusters:
        chosen=None
        for seed in rows:
            window=[r for r in rows if seed[0]<=r[0]<=seed[0]+10_000_000 and np.isfinite(r[2]) and r[2]>0]
            if len(set(r[1] for r in window))==3:chosen=window;break
        x={'header_ns':rows[0][0],'time_s':(rows[0][0]-start)/1e9,'rolling':rolling,'edges_seen':len(set(r[1] for r in rows)),'positive_edges_seen':len(set(r[1] for r in rows if np.isfinite(r[2]) and r[2]>0)),'valid':0,'disposition':'MISSING_INVALID_OR_SPAN','d12_m':None,'d13_m':None,'d23_m':None,'x202_m':None,'y202_m':None,'x203_m':None,'y203_m':None,'directions_used':0,'span_ms':None,'shape_q':None}
        if chosen:
            directions={}
            for r in chosen:directions.setdefault((r[3],r[4]),r)
            chosen=list(directions.values());dist=[float(np.mean([r[2] for r in chosen if r[1]==i])) for i in range(3)]
            a=Ranges();f=Form();assert lib.zju_coop_three_node_ranges_init(C.byref(a))==0 and a.size==C.sizeof(a);assert lib.zju_coop_three_node_formation_init(C.byref(f))==0 and f.size==C.sizeof(f)
            a.ids[:]=[1,2,3];a.d12,a.d13,a.d23=dist;a.height=.001;assert lib.zju_coop_solve_three_node_formation(C.byref(a),C.byref(f))==0
            x.update(header_ns=min(r[0] for r in chosen),time_s=(min(r[0] for r in chosen)-start)/1e9,valid=int(f.status==0),disposition=str(f.status),d12_m=dist[0],d13_m=dist[1],d23_m=dist[2],directions_used=len(chosen),span_ms=(max(r[0] for r in chosen)-min(r[0] for r in chosen))/1e6)
            if x['valid']:x.update(x202_m=f.x[1],y202_m=f.y[1],x203_m=f.x[2],y203_m=f.y[2],shape_q=2*np.sqrt(3)*dist[0]*f.y[2]/sum(d*d for d in dist))
        records.append(x)
    write(f'formation_{policy}_epochs.csv',list(records[0]),records)
    scope=[x for x in records if start<=x['header_ns']<=end]
    times=np.array([x['header_ns'] for x in scope if x['valid']],np.int64)
    S['formation_'+policy]={'clusters':len(scope),'valid':int(len(times)),'valid_fraction_of_observed':float(len(times)/len(scope)),'complete_within_10ms':sum(x['disposition']!='MISSING_INVALID_OR_SPAN' for x in scope),'dispositions':dict(Counter(x['disposition'] for x in scope)),'duplicates_removed':duplicates,'invalid_measurement_count_all':invalid,'valid_rate_hz':len(times)/((end-start)/1e9),'max_valid_output_gap_s':float(np.diff(times).max()/1e9) if len(times)>1 else None,'scope':'Observed clusters include invalid distances; same rolling split at >100ms; earliest positive all-three-edge10ms window; mean reciprocal directions; unchanged SDK geometry. Offline coverage, not ROS/DDS replay; entirely unobserved rounds are unknown.'}
S['shared_input_counts']={}
for b in [201,202,203]:
    rows=read(f'uwb_shared_{b}.csv');S['shared_input_counts'][str(b)]=dict(Counter(str(x['src'])+str(x['dst']) for x in rows))
(O/'evaluation_summary.json').write_text(json.dumps(S,ensure_ascii=False,indent=2,allow_nan=False))

tri=read('gnss_triads.csv');t=np.array([int(x['header_ns']) for x in tri],np.int64);xy=[]
for b in [201,202,203]:
    rows=read(f'gnss_{b}_enu.csv');tt=np.array([int(x['header_ns']) for x in rows],np.int64);p=np.array([[float(x['east_m']),float(x['north_m'])] for x in rows]);idx=np.searchsorted(tt,t);idx=np.minimum(idx,len(tt)-1)
    prev=np.maximum(0,idx-1);idx=np.where(abs(tt[prev]-t)<abs(tt[idx]-t),prev,idx);xy.append(p[idx])
xy=np.stack(xy,axis=1);active=[]
for i,stamp in enumerate(t):
    j=max(0,int(np.searchsorted(t,int(stamp)-5_000_000_000)))
    if abs(int(stamp)-int(t[j])-5_000_000_000)<300_000_000 and np.linalg.norm(xy[i]-xy[j],axis=1).max()>=3:active.append((j,i))
phases=[('whole_record',start,end+1)]
if active:
    mstart=int(t[active[0][0]]);mend=int(t[active[-1][1]])
    phases=[('initial_quiet',start,mstart),('motion_envelope',mstart,mend),('final_quiet',mend,end+1)]
geom=read('formation_reference201_epochs.csv');diff=read('uwb_gnss_consistency.csv');phase_rows=[]
for name,a,b in phases:
    gg=[x for x in geom if a<=int(x['header_ns'])<b];eligible=sum(a<=int(x)<b for x in t);vv=[x for x in gg if x['valid']=='1']
    v={'name':name,'start_ns':a,'end_ns':b,'duration_s':(b-a)/1e9,'observed_clusters':len(gg),'valid':len(vv),'valid_fraction_of_observed':len(vv)/len(gg) if gg else None,'gnss_epochs':int(eligible),'directional':{}}
    for link in ['12','13','23','21','31','32']:
        d=[x for x in diff if a<=int(x['header_ns'])<b and str(x['src'])+str(x['dst'])==link];v['directional'][link]={'coverage':len(d)/eligible if eligible else None,'difference':stats([float(x['slant_difference_m']) for x in d])}
    qs=[float(x['shape_q']) for x in vv];v['triangle_shape']={'quality_median':float(np.median(qs)) if qs else None,'fraction_below_0_05':float(np.mean(np.array(qs)<.05)) if qs else None}
    phase_rows.append(v)
profile={'definition':'Any GNSS horizontal displacement >=3m over5s; first-to-last motion envelope includes stops; descriptive label, not ground truth. Threshold can flag GNSS jumps.','phases':phase_rows}
(O/'phase_summary.json').write_text(json.dumps(profile,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps({'batch':O.name,'span_s':(end-start)/1e9,'geometry':S['formation_reference201'],'phases':phase_rows},ensure_ascii=False))
