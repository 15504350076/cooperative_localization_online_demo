#!/usr/bin/env python3
"""Check reciprocal fallback and actual reference-201 input coverage separately."""
import csv,ctypes as C,json,sys
from pathlib import Path
from collections import defaultdict,Counter
import numpy as np
O=Path(sys.argv[1]);S=json.loads((O/'evaluation_summary.json').read_text());start=S['common_start_ns'];end=S['common_end_ns']
def read(name):
 with (O/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
class Ranges(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('ids',C.c_uint32*3),('reserved',C.c_uint32),('d12',C.c_double),('d13',C.c_double),('d23',C.c_double),('height',C.c_double)]
class Form(C.Structure):_fields_=[('size',C.c_uint32),('abi',C.c_uint32),('status',C.c_int32),('reserved0',C.c_uint32),('ids',C.c_uint32*3),('reserved1',C.c_uint32),('x',C.c_double*3),('y',C.c_double*3),('area',C.c_double)]
lib=C.CDLL(str(O.parent/'rte_latest_static_20261203_220728/build/libzju_coop.so'))
lib.zju_coop_three_node_ranges_init.argtypes=[C.POINTER(Ranges)];lib.zju_coop_three_node_formation_init.argtypes=[C.POINTER(Form)];lib.zju_coop_solve_three_node_formation.argtypes=[C.POINTER(Ranges),C.POINTER(Form)]
edge={tuple([1,2]):0,tuple([1,3]):1,tuple([2,3]):2}
policies={'pooled':[x for b in [201,202,203] for x in read(f'uwb_own_{b}.csv')],'reference201':read('uwb_shared_201.csv')}
for policy,source in policies.items():
 groups=defaultdict(list);seen=set();duplicates=0
 for row in source:
  key=(int(row['src']),int(row['dst']),int(row['rolling']),int(row['header_ns']))
  if key in seen:duplicates+=1;continue
  seen.add(key);pair=tuple(sorted(key[:2]));d=float(row['distance_m'])
  if pair in edge and np.isfinite(d) and d>0:groups[key[2]].append((key[3],edge[pair],d,key[0],key[1]))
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
   window=[r for r in rows if seed[0]<=r[0]<=seed[0]+10_000_000]
   if len(set(r[1] for r in window))==3:chosen=window;break
  x={'header_ns':rows[0][0],'time_s':(rows[0][0]-start)/1e9,'rolling':rolling,'edges_seen':len(set(r[1] for r in rows)),'valid':0,'disposition':'MISSING_OR_SPAN','d12_m':None,'d13_m':None,'d23_m':None,'x202_m':None,'y202_m':None,'x203_m':None,'y203_m':None,'directions_used':0,'span_ms':None}
  if chosen:
   # One earliest value per direction, then equal-weight reciprocal mean per edge.
   directions={}
   for r in chosen:directions.setdefault((r[3],r[4]),r)
   chosen=list(directions.values());dist=[float(np.mean([r[2] for r in chosen if r[1]==i])) for i in range(3)]
   a=Ranges();f=Form();assert lib.zju_coop_three_node_ranges_init(C.byref(a))==0 and a.size==C.sizeof(a);assert lib.zju_coop_three_node_formation_init(C.byref(f))==0 and f.size==C.sizeof(f)
   a.ids[:]=[1,2,3];a.d12,a.d13,a.d23=dist;a.height=.001;assert lib.zju_coop_solve_three_node_formation(C.byref(a),C.byref(f))==0
   x.update(header_ns=min(r[0] for r in chosen),time_s=(min(r[0] for r in chosen)-start)/1e9,valid=int(f.status==0),disposition=str(f.status),d12_m=dist[0],d13_m=dist[1],d23_m=dist[2],directions_used=len(chosen),span_ms=(max(r[0] for r in chosen)-min(r[0] for r in chosen))/1e6)
   if x['valid']:x.update(x202_m=f.x[1],y202_m=f.y[1],x203_m=f.x[2],y203_m=f.y[2])
  records.append(x)
 with (O/f'formation_{policy}_epochs.csv').open('w',encoding='utf-8-sig',newline='') as h:
  w=csv.DictWriter(h,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
 scope=[x for x in records if start<=x['header_ns']<=end]
 S['formation_'+policy]={'clusters':len(scope),'valid':sum(x['valid'] for x in scope),'complete_within_10ms':sum(x['disposition']!='MISSING_OR_SPAN' for x in scope),'dispositions':dict(Counter(x['disposition'] for x in scope)),'duplicates_removed':duplicates,'scope':'positive finite measurements; same rolling and earliest all-three-edge10ms window; reciprocal directions averaged; unchanged SDK geometry; offline support/coverage, not online timing replay'}
(O/'evaluation_summary.json').write_text(json.dumps(S,ensure_ascii=False,indent=2,allow_nan=False))
print(json.dumps({k:v for k,v in S.items() if k.startswith('formation')},ensure_ascii=False))
