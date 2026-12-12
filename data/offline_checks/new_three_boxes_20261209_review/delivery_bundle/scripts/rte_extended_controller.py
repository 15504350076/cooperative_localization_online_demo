import csv,heapq,hashlib,json,pathlib,subprocess,time
from concurrent.futures import ThreadPoolExecutor,as_completed
import numpy as np
O=pathlib.Path(__file__).parent;P=json.loads((O/'rte_protocol.json').read_text());DT=np.dtype([('t','<u8'),('received','<u8'),('gyro','<f8',3),('accel','<f8',3)])
cases=[]
def run(c):
    t=time.monotonic()
    with (O/(c['name']+'.log')).open('w') as f:p=subprocess.run([str(O/'evaluate_rte_gate1'),str(O/c['input_file']),str(O/c['output_file'])],stdout=f,stderr=subprocess.STDOUT)
    return {'case':c['name'],'exit':p.returncode,'wall_s':time.monotonic()-t}
with ThreadPoolExecutor(max_workers=2) as pool:
    futures=[]
    for batch in ['A_1051','B_1439']:
        base=next(c for c in P['cases'] if c['batch']==batch and 'transition' in c['name']);c=dict(base);a=base['start_ns'];z=a+600_000_000_000;b=O/batch
        c.update(name=batch+'_transition_600s_gate1',end_ns=z,duration_s=600.,criterion='First600s from the identical transition start. Fixed1m initialization motion gate; all other settings unchanged. This tests persistence after the150s diagnostic and is not a full-record evaluation.')
        raw=[np.memmap(b/f'inputs/imu_{box}_raw_flu.bin',dtype=DT,mode='r') for box in [201,202,203]];imus=[]
        for ar in raw:
            lo,hi=np.searchsorted(ar['t'],[a,z],side='left');imus.append(ar[lo:hi])
        with (b/'uwb_shared_201.csv').open(encoding='utf-8-sig') as f:rr=sorted([x for x in csv.DictReader(f) if a<=int(x['header_ns'])<=z and np.isfinite(float(x['distance_m']))],key=lambda x:int(x['header_ns']))
        def imugen(n):
            for i,x in enumerate(imus[n]):yield int(x['t']),0,n,i
        def rgen():
            for i,x in enumerate(rr):yield int(x['header_ns']),1,0,i
        c['input_file']=c['name']+'_input.csv';c['output_file']=c['name']+'_output.csv'
        with (O/c['input_file']).open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['kind','timestamp_ns','node_id','target_id']+[f'v{k}' for k in range(10)])
            for t,kind,n,i in heapq.merge(*(imugen(n) for n in range(3)),rgen()):
                if kind==0:
                    x=imus[n][i];w.writerow(['I',t,n+1,0]+[format(float(v),'.17g') for v in [*x['gyro'],*x['accel'],0,0,0,0]])
                else:
                    x=rr[i];w.writerow(['R',t,int(x['src']),int(x['dst']),format(float(x['distance_m']),'.17g'),.1,0,0,0,0,0,0,0,0])
        c.update(raw_imu_count=[len(x) for x in imus],range_count=len(rr),input_sha256=hashlib.sha256((O/c['input_file']).read_bytes()).hexdigest())
        cases.append(c);(O/'rte_extended_protocol.json').write_text(json.dumps({'cases':cases,'scope':'Two conditional10min replays;1m motion gate, all other settings from baseline. No parameter sweep and no GNSS measurement input.','source_variant':'evaluate_rte_gate1.cpp'},ensure_ascii=False,indent=2));futures.append(pool.submit(run,c))
    results=[]
    for future in as_completed(futures):
        results.append(future.result());(O/'rte_extended_run_results.json').write_text(json.dumps(results,indent=2))
(O/'rte_extended_complete.json').write_text(json.dumps({'ok':all(x['exit']==0 for x in results),'results':results},indent=2))
