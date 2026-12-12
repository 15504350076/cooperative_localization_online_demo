import csv,json,pathlib
from collections import Counter
import numpy as np
O=pathlib.Path(__file__).parent;result={}
def read(p):
    with p.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
for batch in ['A_1051','B_1439']:
    name=batch+'_transition_600s_gate1_clean';rows=read(O/(name+'_output.csv'));ready={int(x['state_timestamp_ns']):x for x in rows if x['status']=='1'};comp=read(O/(name+'_gnss_comparison.csv'));raw=read(O/batch/'uwb_shared_201.csv');v={'ready_active_edge_counts':dict(Counter(x['active_edges'] for x in ready.values())),'edges':{},'worst_examples':[]}
    for edge in ['12','13','23']:
        rr=[x for x in raw if x['src']+x['dst']==edge and np.isfinite(float(x['distance_m'])) and float(x['distance_m'])>0];times=np.array([int(x['header_ns']) for x in rr],np.int64);out=[]
        for x in comp:
            t=int(x['rte_state_ns']);i=int(np.searchsorted(times,t));j=min([k for k in [i-1,i] if 0<=k<len(times)],key=lambda k:abs(int(times[k])-t))
            if abs(int(times[j])-t)>100_000_000:continue
            r=rr[j];snapshot=ready[t];out.append({'rte_state_ns':t,'elapsed_s':x['elapsed_s'],'edge':edge,'active_edges':int(snapshot['active_edges']),'internal_fit_rms_m':float(snapshot['rms_m']),'rte_pair_m':float(x['rte_'+edge+'_m']),'gnss_horizontal_m':float(x['gnss_horizontal_'+edge+'_m']),'gnss_slant_m':float(x['gnss_slant_'+edge+'_m']),'uwb_header_ns':int(r['header_ns']),'raw_uwb_m':float(r['distance_m']),'rte_minus_uwb_m':float(x['rte_'+edge+'_m'])-float(r['distance_m'])})
        d=np.array([x['rte_minus_uwb_m'] for x in out]);v['edges'][edge]={'n':len(out),'rms_m':float(np.sqrt(np.mean(d*d))),'max_abs_m':float(abs(d).max()),'count_abs_over1m':int((abs(d)>1).sum())};v['worst_examples']+=sorted(out,key=lambda x:abs(x['rte_minus_uwb_m']),reverse=True)[:3]
    result[name]=v
(O/'ready_quality_audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))

